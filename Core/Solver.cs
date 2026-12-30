using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Threading;
using System.Threading.Tasks;
using Clipper2Lib;

namespace PlyNest.Core
{
  /// <summary>
  /// Minimises sheet count, then packs the emptiest sheet as tightly as possible.
  /// Placement is exact (no-fit regions); the search is ruin-and-recreate on every core.
  /// </summary>
  public sealed class Solver
  {
    readonly struct Placed
    {
      public readonly int Item; public readonly Orientation O; public readonly long X, Y;
      public Placed(int item, Orientation o, long x, long y) { Item = item; O = o; X = x; Y = y; }
    }

    readonly struct Region
    {
      public readonly Paths64 Free; public readonly int Applied;
      public Region(Paths64 free, int applied) { Free = free; Applied = applied; }
    }

    sealed class Sheet
    {
      public List<Placed> Items = new();
      public double Area;
      public Dictionary<int, Region> Cache = new();
      public Sheet Clone() => new() { Items = new List<Placed>(Items), Area = Area, Cache = new Dictionary<int, Region>(Cache) };
    }

    sealed class Layout
    {
      public List<Sheet> Sheets = new();
      public List<int> Unplaced = new();
      /// <summary>Shares sheets with the original; callers clone a sheet before changing it.</summary>
      public Layout Share() => new() { Sheets = new List<Sheet>(Sheets), Unplaced = new List<int>(Unplaced) };
      /// <summary>Copy that is safe to hand to another thread.</summary>
      public Layout Detach()
      {
        var l = new Layout { Unplaced = new List<int>(Unplaced) };
        foreach (var s in Sheets) l.Sheets.Add(new Sheet { Items = new List<Placed>(s.Items), Area = s.Area });
        return l;
      }
    }

    readonly Problem _p;
    readonly object _lock = new();
    readonly Stopwatch _clock = new();
    Layout? _best;
    double _bestTail = double.MaxValue;
    int _bestVersion;
    double _lastGain;
    int _lowerBound = 1;
    long _iterations;
    CancellationToken _ct;

    Solver(Problem p) { _p = p; }

    public static NestResult Solve(IReadOnlyList<NestPart> parts, NestSettings settings,
      CancellationToken ct = default, Action<NestProgress>? progress = null)
    {
      var problem = new Problem(parts, settings);
      var r = new Solver(problem).Run(ct, progress);
      r.Unfit.AddRange(problem.Unfit);
      return r;
    }

    NestResult Run(CancellationToken ct, Action<NestProgress>? progress)
    {
      _ct = ct;
      _clock.Start();
      var result = new NestResult();
      if (_p.Items.Count == 0) return result;
      double limit = Math.Max(0.5, _p.S.TimeLimitSeconds);
      int threads = Math.Max(1, _p.S.Threads);

      using var ticker = progress == null ? null : new Timer(_ =>
      {
        Layout? b; lock (_lock) b = _best;
        progress(new NestProgress(Math.Min(1, _clock.Elapsed.TotalSeconds / limit), b?.Sheets.Count ?? 0, _lowerBound));
      }, null, 100, 200);

      _lowerBound = _p.LowerBound(ct);
      var workers = new Task[threads];
      for (int t = 0; t < threads; t++)
      {
        int id = t;
        workers[t] = Task.Factory.StartNew(() => Work(id, limit), CancellationToken.None, TaskCreationOptions.LongRunning, TaskScheduler.Default);
      }
      Task.WaitAll(workers);

      result.Cancelled = ct.IsCancellationRequested;
      result.Seconds = _clock.Elapsed.TotalSeconds;
      result.Iterations = _iterations;
      result.LowerBound = _lowerBound;
      if (_best == null) return result;

      // Fullest sheets first, so the reusable offcut is on the last one.
      _best.Sheets.Sort((a, b) => Tail(a).CompareTo(Tail(b)) * -1);
      result.SheetCount = _best.Sheets.Count;
      result.Utilization = new double[result.SheetCount];
      for (int j = 0; j < result.SheetCount; j++)
      {
        result.Utilization[j] = _best.Sheets[j].Area / ((double)_p.W * _p.H);
        foreach (var q in _best.Sheets[j].Items)
        {
          var it = _p.Items[q.Item];
          result.Placements.Add(new Placement
          {
            Part = it.part, Copy = it.copy, Sheet = j, AngleDegrees = q.O.Angle,
            RefX = it.refX, RefY = it.refY, X = q.X / _p.Scale, Y = q.Y / _p.Scale
          });
        }
      }
      return result;
    }

    bool Expired(double at) => _ct.IsCancellationRequested || _clock.Elapsed.TotalSeconds >= at;

    // ---- worker ---------------------------------------------------------------------------------

    void Work(int id, double limit)
    {
      var rng = new Random(_p.S.Seed * 7919 + id * 104729);
      for (int k = 0; k < 4; k++)
      {
        if (_ct.IsCancellationRequested || (k > 0 && (Expired(limit * 0.3) || AtBound()))) break;
        Construct(id * 4 + k, rng);
      }
      ReduceSheets(rng, limit * 0.8);
      CompactTail(rng, limit);
    }

    /// <summary>Sheet count is proven minimal and tightening the last sheet has stopped paying off.</summary>
    bool Settled()
    {
      lock (_lock) return _best != null && _best.Sheets.Count <= _lowerBound &&
        _clock.Elapsed.TotalSeconds - _lastGain > Math.Max(3, 0.2 * _p.S.TimeLimitSeconds);
    }

    bool AtBound() { lock (_lock) return _best != null && _best.Sheets.Count <= _lowerBound; }

    void Construct(int variant, Random rng)
    {
      var order = new List<int>(_p.Items.Count);
      for (int i = 0; i < _p.Items.Count; i++) order.Add(i);
      double noise = variant < 6 ? 0 : 0.3;
      bool bySize = variant % 2 == 1;
      SortDescending(order, rng, noise, bySize);
      var rule = Rule.Fixed(variant / 2 % 3);
      var l = new Layout();
      foreach (int item in order)
      {
        if (_ct.IsCancellationRequested) return;
        bool done = false;
        for (int j = 0; j < l.Sheets.Count && !done; j++) done = TryPlace(l.Sheets[j], item, rule, rng, 0, true);
        if (done) continue;
        var s = new Sheet();
        if (!TryPlace(s, item, rule, rng, 0, true)) throw new InvalidOperationException("A part that fits an empty sheet could not be placed.");
        l.Sheets.Add(s);
      }
      Offer(l);
    }

    /// <summary>Records a complete layout if it beats the best one.</summary>
    void Offer(Layout l)
    {
      double tail = LayoutTail(l, out _);
      lock (_lock)
      {
        if (_best != null && (l.Sheets.Count > _best.Sheets.Count || (l.Sheets.Count == _best.Sheets.Count && tail >= _bestTail))) return;
        _best = l.Detach(); _bestTail = tail; _bestVersion++; _lastGain = _clock.Elapsed.TotalSeconds;
      }
    }

    /// <summary>
    /// Drop one sheet, then search for a way to place its parts on the remaining ones.
    /// Every success removes a sheet for good.
    /// </summary>
    void ReduceSheets(Random rng, double until)
    {
      while (!Expired(until) && !AtBound())
      {
        Layout cur; int target;
        lock (_lock)
        {
          if (_best == null) return;
          cur = _best.Detach(); target = _best.Sheets.Count - 1;
        }
        // Mostly drop the emptiest sheet; sometimes another, for diversity.
        int drop = 0;
        for (int j = 1; j < cur.Sheets.Count; j++) if (cur.Sheets[j].Area < cur.Sheets[drop].Area) drop = j;
        if (rng.NextDouble() < 0.25) drop = rng.Next(cur.Sheets.Count);
        foreach (var q in cur.Sheets[drop].Items) cur.Unplaced.Add(q.Item);
        cur.Sheets.RemoveAt(drop);

        double total = 0;
        foreach (var it in _p.Items) total += it.shape.Area;
        var weight = new double[_p.Items.Count];
        Array.Fill(weight, 1.0);
        double Cost(Layout l) { double c = 0; foreach (int i in l.Unplaced) c += weight[i] * _p.Items[i].shape.Area; return c / total; }

        double cost = Cost(cur), bestCost = cost;
        int stale = 0;
        while (!Expired(until))
        {
          lock (_lock) if (_best!.Sheets.Count <= target) break; // another worker got there first
          Interlocked.Increment(ref _iterations);
          var next = Ruin(cur, rng, -1);
          Recreate(next, rng, -1);
          if (next.Unplaced.Count == 0) { next.Sheets.RemoveAll(s => s.Items.Count == 0); Offer(next); break; }
          double c = Cost(next);
          double temp = 0.02 * Math.Pow(0.02, Math.Min(1, stale / 1500.0));
          if (c <= cost || rng.NextDouble() < Math.Exp((cost - c) / temp)) { cur = next; cost = c; }
          if (c < bestCost - 1e-12) { bestCost = c; stale = 0; }
          else if (++stale % 200 == 0)
          {
            // Parts that keep being left out become more expensive to leave out.
            foreach (int i in cur.Unplaced) weight[i] *= 1.3;
            cost = Cost(cur); bestCost = cost;
            if (stale >= 3000) break;
          }
        }
      }
    }

    /// <summary>With the sheet count settled, move parts off the emptiest sheet and tighten what is left on it.</summary>
    void CompactTail(Random rng, double until)
    {
      Layout cur; int version;
      lock (_lock) { if (_best == null) return; cur = _best.Detach(); version = _bestVersion; }
      double cost = LayoutTail(cur, out int tail), start = _clock.Elapsed.TotalSeconds, span = Math.Max(0.1, until - start);
      double mine = cost;
      int stale = 0;
      while (!Expired(until) && !Settled())
      {
        Interlocked.Increment(ref _iterations);
        var next = Ruin(cur, rng, tail);
        Recreate(next, rng, tail);
        if (next.Unplaced.Count > 0) { stale++; continue; }
        if (next.Sheets.RemoveAll(s => s.Items.Count == 0) > 0)
        {
          Offer(next); cur = next; cost = LayoutTail(cur, out tail); mine = cost; stale = 0;
          continue;
        }
        double c = LayoutTail(next, out int nt);
        double frac = (_clock.Elapsed.TotalSeconds - start) / span;
        double temp = 0.01 * Math.Pow(0.01, frac);
        if (c <= cost || rng.NextDouble() < Math.Exp((cost - c) / temp)) { cur = next; cost = c; tail = nt; }
        if (c < mine - 1e-9) { mine = c; stale = 0; Offer(next); }
        else if (++stale % 400 == 0)
        {
          lock (_lock) if (_bestVersion != version || cost > _bestTail)
          { cur = _best!.Detach(); version = _bestVersion; cost = LayoutTail(cur, out tail); mine = Math.Min(mine, cost); }
        }
      }
    }

    // ---- objective ------------------------------------------------------------------------------

    /// <summary>Share of a sheet consumed when its parts are cut off with one straight cut, plus a small density term.</summary>
    double Tail(Sheet s)
    {
      long mx = 0, my = 0; double sx = 0, sy = 0, a = 0;
      foreach (var q in s.Items)
      {
        mx = Math.Max(mx, q.X + q.O.MaxX); my = Math.Max(my, q.Y + q.O.MaxY);
        double w = q.O.Shape.Area; a += w;
        sx += w * (q.X + 0.5 * (q.O.MinX + q.O.MaxX)); sy += w * (q.Y + 0.5 * (q.O.MinY + q.O.MaxY));
      }
      if (a == 0) return 0;
      double ux = mx / (double)_p.W + 0.05 * sx / a / _p.W, uy = my / (double)_p.H + 0.05 * sy / a / _p.H;
      return Math.Min(ux, uy) + 0.3 * a / ((double)_p.W * _p.H);
    }

    double LayoutTail(Layout l, out int sheet)
    {
      double best = double.MaxValue; sheet = 0;
      for (int j = 0; j < l.Sheets.Count; j++) { double t = Tail(l.Sheets[j]); if (t < best) { best = t; sheet = j; } }
      return best;
    }

    // ---- moves ----------------------------------------------------------------------------------

    void SortDescending(List<int> order, Random rng, double noise, bool bySize)
    {
      var key = new Dictionary<int, double>(order.Count);
      foreach (int i in order)
      {
        var s = _p.Items[i].shape;
        key[i] = Math.Log(bySize ? s.Size * s.Size : s.Area) + noise * Gauss(rng);
      }
      order.Sort((a, b) => key[b].CompareTo(key[a]));
    }

    static double Gauss(Random r) => Math.Sqrt(-2 * Math.Log(1 - r.NextDouble())) * Math.Cos(2 * Math.PI * r.NextDouble());

    Layout Ruin(Layout src, Random rng, int tail)
    {
      var l = src.Share();
      int n = l.Sheets.Count;
      int hits = n == 1 ? 1 : 1 + rng.Next(Math.Min(2, n));
      int first = -1;
      for (int h = 0; h < hits; h++)
      {
        int j = tail >= 0 && h == 0 && rng.NextDouble() < 0.8 ? tail : rng.Next(n);
        if (j == first) continue;
        first = j;
        var s = l.Sheets[j];
        if (s.Items.Count == 0) continue;
        int max = Math.Min(s.Items.Count, 12);
        int count = rng.NextDouble() < 0.06 ? s.Items.Count : 1 + rng.Next(max);

        // Remove a neighbourhood, so the freed space is contiguous.
        double cx = rng.NextDouble() * _p.W, cy = rng.NextDouble() * _p.H;
        var d = new List<(double d, int i)>(s.Items.Count);
        for (int i = 0; i < s.Items.Count; i++)
        {
          var q = s.Items[i];
          double dx = Math.Max(0, Math.Max(q.X + q.O.MinX - cx, cx - (q.X + q.O.MaxX)));
          double dy = Math.Max(0, Math.Max(q.Y + q.O.MinY - cy, cy - (q.Y + q.O.MaxY)));
          d.Add((dx * dx + dy * dy, i));
        }
        d.Sort((a, b) => a.d.CompareTo(b.d));
        var gone = new HashSet<int>();
        for (int i = 0; i < count; i++) gone.Add(d[i].i);

        var t = new Sheet();
        for (int i = 0; i < s.Items.Count; i++)
          if (gone.Contains(i)) l.Unplaced.Add(s.Items[i].Item);
          else { t.Items.Add(s.Items[i]); t.Area += s.Items[i].O.Shape.Area; }
        l.Sheets[j] = t;
      }
      return l;
    }

    void Recreate(Layout l, Random rng, int tail)
    {
      var todo = l.Unplaced;
      l.Unplaced = new List<int>();
      double r = rng.NextDouble();
      SortDescending(todo, rng, r < 0.6 ? 0.35 : r < 0.9 ? 1.0 : 5.0, rng.NextDouble() < 0.3);
      var rule = Rule.Random(rng);
      var order = new int[l.Sheets.Count];
      for (int i = 0; i < order.Length; i++) order[i] = i;
      for (int i = order.Length - 1; i > 0; i--) { int k = rng.Next(i + 1); (order[i], order[k]) = (order[k], order[i]); }
      if (tail >= 0) { int at = Array.IndexOf(order, tail); (order[at], order[^1]) = (order[^1], order[at]); }

      var owned = new bool[l.Sheets.Count];
      Shape? failed = null;
      foreach (int item in todo)
      {
        bool done = false;
        if (!ReferenceEquals(failed, _p.Items[item].shape))
          foreach (int j in order)
          {
            var s = l.Sheets[j];
            if (s.Area + _p.Items[item].shape.Area > _p.UsableArea * 1.0001) continue;
            if (!owned[j]) { s = s.Clone(); }
            if (!TryPlace(s, item, rule, rng, 0.02, false)) { if (!owned[j]) KeepCache(l.Sheets[j], s); continue; }
            l.Sheets[j] = s; owned[j] = true; done = true;
            break;
          }
        if (!done) { l.Unplaced.Add(item); failed = _p.Items[item].shape; }
      }
    }

    /// <summary>A failed attempt still computed free regions for an unchanged sheet; keep them.</summary>
    static void KeepCache(Sheet original, Sheet probe) => original.Cache = probe.Cache;

    // ---- placement ------------------------------------------------------------------------------

    readonly struct Rule
    {
      public readonly double Wx, Wy;
      Rule(double x, double y) { Wx = x; Wy = y; }
      public static Rule Fixed(int k) => k == 0 ? new Rule(1, 0.03) : k == 1 ? new Rule(0.03, 1) : new Rule(1, 1);
      public static Rule Random(Random r)
      {
        double u = r.NextDouble();
        if (u < 0.45) return new Rule(1, 0.02 + 0.2 * r.NextDouble());
        if (u < 0.75) return new Rule(0.02 + 0.2 * r.NextDouble(), 1);
        return new Rule(0.3 + r.NextDouble(), 0.3 + r.NextDouble());
      }
    }

    bool TryPlace(Sheet s, int item, Rule rule, Random rng, double blink, bool alignedOnly)
    {
      var shape = _p.Items[item].shape;
      if (s.Area + shape.Area > _p.UsableArea * 1.0001) return false;
      var allowed = shape.Allowed;
      int count = allowed.Count, skip = 0, tries = count;
      if (count > 6 && !alignedOnly) { tries = 6; skip = -1; }
      else if (alignedOnly) tries = shape.AlignedCount;

      Orientation? bo = null; long bx = 0, by = 0; double best = double.MaxValue;
      for (int k = 0; k < tries; k++)
      {
        var o = skip == 0 ? allowed[k] : k < 2 ? allowed[rng.Next(shape.AlignedCount)] : allowed[rng.Next(count)];
        var free = Free(s, o);
        foreach (var path in free)
          foreach (var v in path)
          {
            double score = rule.Wx * (v.X + o.MaxX) + rule.Wy * (v.Y + o.MaxY);
            if (score >= best) continue;
            if (blink > 0 && rng.NextDouble() < blink) continue;
            best = score; bo = o; bx = v.X; by = v.Y;
          }
      }
      if (bo == null) return false;
      bx = Clamp(bx, bo.X0, bo.X1); by = Clamp(by, bo.Y0, bo.Y1);
      s.Items.Add(new Placed(item, bo, bx, by));
      s.Area += shape.Area;
      return true;
    }

    static long Clamp(long v, long a, long b) => a > b ? (a + b) / 2 : v < a ? a : v > b ? b : v;

    /// <summary>All offsets at which orientation o fits on the sheet without touching anything already there.</summary>
    Paths64 Free(Sheet s, Orientation o)
    {
      Paths64 free; int from;
      if (s.Cache.TryGetValue(o.Id, out var r))
      {
        if (r.Applied == s.Items.Count || r.Free.Count == 0) return r.Free;
        free = r.Free; from = r.Applied;
      }
      else
      {
        free = new Paths64 { Problem.RectPath(o.X0 - Problem.Eps, o.Y0 - Problem.Eps, o.X1 + Problem.Eps, o.Y1 + Problem.Eps) };
        from = 0;
      }
      // Subtract in small batches: a full sheet usually rules a part out after a few neighbours.
      const int batch = 6;
      var clips = new Paths64();
      for (int i = from; i < s.Items.Count && free.Count > 0;)
      {
        var box = Clipper.GetBounds(free);
        clips.Clear();
        for (int n = 0; i < s.Items.Count && n < batch; i++)
        {
          var q = s.Items[i];
          var (paths, b) = _p.NoFit.Get(q.O, o);
          if (b.left + q.X >= box.right || b.right + q.X <= box.left || b.top + q.Y >= box.bottom || b.bottom + q.Y <= box.top) continue;
          n++;
          foreach (var p in paths)
          {
            var t = new Path64(p.Count);
            foreach (var v in p) t.Add(new Point64(v.X + q.X, v.Y + q.Y));
            clips.Add(t);
          }
        }
        if (clips.Count > 0) free = Clipper.Difference(free, clips, FillRule.NonZero);
      }
      s.Cache[o.Id] = new Region(free, s.Items.Count);
      return free;
    }
  }
}
