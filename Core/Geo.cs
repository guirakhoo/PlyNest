using System;
using System.Collections.Generic;
using Clipper2Lib;

namespace PlyNest.Core
{
  /// <summary>Polygon helpers. Integer paths are in solver units; outer loops are counter-clockwise.</summary>
  public static class Geo
  {
    /// <summary>Sine and cosine in degrees, exact at multiples of 90.</summary>
    public static void SinCos(double degrees, out double s, out double c)
    {
      double q = degrees / 90.0;
      double r = Math.Round(q);
      if (Math.Abs(q - r) < 1e-12)
      {
        switch ((((long)r % 4) + 4) % 4)
        {
          case 0: s = 0; c = 1; return;
          case 1: s = 1; c = 0; return;
          case 2: s = 0; c = -1; return;
          default: s = -1; c = 0; return;
        }
      }
      double a = degrees * Math.PI / 180.0;
      s = Math.Sin(a); c = Math.Cos(a);
    }

    public static PathD Oriented(PathD p, bool ccw)
    {
      bool isCcw = Clipper.Area(p) > 0;
      if (isCcw == ccw) return p;
      var r = new PathD(p);
      r.Reverse();
      return r;
    }

    /// <summary>Drops repeated points and an explicit closing point.</summary>
    public static PathD Clean(PathD p, double eps)
    {
      var r = new PathD(p.Count);
      foreach (var q in p)
        if (r.Count == 0 || Dist2(r[^1], q) > eps * eps) r.Add(q);
      while (r.Count > 1 && Dist2(r[0], r[^1]) <= eps * eps) r.RemoveAt(r.Count - 1);
      return r;
    }

    static double Dist2(PointD a, PointD b) => (a.x - b.x) * (a.x - b.x) + (a.y - b.y) * (a.y - b.y);

    static double SegDist(PointD p, PointD a, PointD b)
    {
      double dx = b.x - a.x, dy = b.y - a.y, l2 = dx * dx + dy * dy;
      double t = l2 <= 0 ? 0 : Math.Clamp(((p.x - a.x) * dx + (p.y - a.y) * dy) / l2, 0, 1);
      double ex = p.x - (a.x + t * dx), ey = p.y - (a.y + t * dy);
      return Math.Sqrt(ex * ex + ey * ey);
    }

    /// <summary>Closed Douglas-Peucker. Reports the largest deviation it actually introduced.</summary>
    public static PathD Simplify(PathD p, double tol, ref double deviation)
    {
      int n = p.Count;
      if (n < 5) return p;
      int a = 0, b = 0;
      double best = -1;
      for (int i = 1; i < n; i++) { double d = Dist2(p[0], p[i]); if (d > best) { best = d; b = i; } }
      best = -1;
      for (int i = 0; i < n; i++) { double d = Dist2(p[b], p[i]); if (d > best) { best = d; a = i; } }
      if (a == b) return p;
      var keep = new bool[n];
      keep[a] = keep[b] = true;
      var stack = new Stack<(int, int)>();
      stack.Push((a, b)); stack.Push((b, a));
      while (stack.Count > 0)
      {
        var (i, j) = stack.Pop();
        double m = -1; int k = -1;
        for (int t = (i + 1) % n; t != j; t = (t + 1) % n)
        {
          double d = SegDist(p[t], p[i], p[j]);
          if (d > m) { m = d; k = t; }
        }
        if (k < 0) continue;
        if (m > tol) { keep[k] = true; stack.Push((i, k)); stack.Push((k, j)); }
        else if (m > deviation) deviation = m;
      }
      var r = new PathD();
      for (int i = 0; i < n; i++) if (keep[i]) r.Add(p[i]);
      return r.Count >= 3 ? r : p;
    }

    public static Path64 Rotate(PathD p, double degrees)
    {
      SinCos(degrees, out double s, out double c);
      var r = new Path64(p.Count);
      foreach (var q in p) r.Add(new Point64(Math.Round(c * q.x - s * q.y), Math.Round(s * q.x + c * q.y)));
      return r;
    }

    /// <summary>Exact rotation by q quarter turns.</summary>
    public static Paths64 Quarter(Paths64 ps, int q)
    {
      q = ((q % 4) + 4) % 4;
      if (q == 0) return ps;
      var r = new Paths64(ps.Count);
      foreach (var p in ps)
      {
        var o = new Path64(p.Count);
        foreach (var v in p)
          o.Add(q == 1 ? new Point64(-v.Y, v.X) : q == 2 ? new Point64(-v.X, -v.Y) : new Point64(v.Y, -v.X));
        r.Add(o);
      }
      return r;
    }

    static Int128 Cross(Point64 a, Point64 b, Point64 c) =>
      (Int128)(b.X - a.X) * (c.Y - b.Y) - (Int128)(b.Y - a.Y) * (c.X - b.X);

    /// <summary>
    /// Splits a region (outers counter-clockwise, holes clockwise) into convex pieces: Delaunay triangles,
    /// then greedy removal of shared edges while the result stays convex.
    /// </summary>
    public static List<Path64> ConvexPieces(Paths64 region)
    {
      if (region.Count == 1 && IsConvex(region[0])) return new List<Path64> { region[0] };
      if (Clipper.Triangulate(region, out Paths64 tris) != TriangulateResult.success || tris.Count == 0 ||
          Math.Abs(SumAbsArea(tris) - Math.Abs(Clipper.Area(region))) > 1e-6 * Math.Abs(Clipper.Area(region)) + 10)
        return HullFallback(region);

      var polys = new List<Path64?>();
      foreach (var t in tris)
      {
        double area = Clipper.Area(t);
        if (area == 0) continue;
        if (area < 0) t.Reverse();
        polys.Add(t);
      }
      var owner = new Dictionary<(Point64, Point64), int>();
      for (int i = 0; i < polys.Count; i++)
      {
        var p = polys[i]!;
        for (int k = 0; k < p.Count; k++) owner[(p[k], p[(k + 1) % p.Count])] = i;
      }
      var edges = new List<(Point64 a, Point64 b, double len)>();
      foreach (var e in owner.Keys)
        if (owner.ContainsKey((e.Item2, e.Item1)) && (e.Item1.X < e.Item2.X || (e.Item1.X == e.Item2.X && e.Item1.Y < e.Item2.Y)))
          edges.Add((e.Item1, e.Item2, Math.Pow(e.Item1.X - e.Item2.X, 2) + Math.Pow(e.Item1.Y - e.Item2.Y, 2)));
      edges.Sort((x, y) => y.len.CompareTo(x.len));

      foreach (var (a, b, _) in edges)
      {
        int i = owner[(a, b)], j = owner[(b, a)];
        if (i == j) continue;
        Path64 p = polys[i]!, q = polys[j]!;
        int pa = p.IndexOf(a), qb = q.IndexOf(b);
        var m = new Path64(p.Count + q.Count - 2);
        // p from b round to a, then q's interior vertices from after a round to before b.
        for (int k = 0; k < p.Count; k++) m.Add(p[(pa + 1 + k) % p.Count]);
        for (int k = 2; k < q.Count; k++) m.Add(q[(qb + k) % q.Count]);
        if (!IsConvex(m)) continue;
        polys[i] = m; polys[j] = null;
        for (int k = 0; k < q.Count; k++) owner[(q[k], q[(k + 1) % q.Count])] = i;
      }
      var res = new List<Path64>();
      foreach (var p in polys) if (p != null) res.Add(p);
      return res;
    }

    static double SumAbsArea(Paths64 ps) { double s = 0; foreach (var p in ps) s += Math.Abs(Clipper.Area(p)); return s; }

    /// <summary>Conservative: treats the part as its convex hull if triangulation fails.</summary>
    static List<Path64> HullFallback(Paths64 region)
    {
      var pts = new List<Point64>();
      foreach (var p in region) pts.AddRange(p);
      return new List<Path64> { Hull(pts) };
    }

    public static Path64 Hull(List<Point64> pts)
    {
      pts.Sort((a, b) => a.X != b.X ? a.X.CompareTo(b.X) : a.Y.CompareTo(b.Y));
      var h = new List<Point64>();
      for (int pass = 0; pass < 2; pass++)
      {
        int start = h.Count;
        for (int i = 0; i < pts.Count; i++)
        {
          var p = pts[pass == 0 ? i : pts.Count - 1 - i];
          while (h.Count >= start + 2 && Cross(h[^2], h[^1], p) <= 0) h.RemoveAt(h.Count - 1);
          h.Add(p);
        }
        h.RemoveAt(h.Count - 1);
      }
      return new Path64(h);
    }

    static bool IsConvex(Path64 p)
    {
      int n = p.Count;
      if (n < 3) return false;
      if (n == 3) return true;
      int turns = 0; // sign changes in x-direction; a convex loop has exactly two
      int last = 0;
      for (int i = 0; i < n; i++)
      {
        var a = p[i]; var b = p[(i + 1) % n]; var c = p[(i + 2) % n];
        if (Cross(a, b, c) < 0) return false;
        int d = Math.Sign(b.X - a.X);
        if (d != 0) { if (last != 0 && d != last) turns++; last = d; }
      }
      return turns <= 2;
    }

    static int LowestIndex(Path64 p)
    {
      int k = 0;
      for (int i = 1; i < p.Count; i++)
        if (p[i].Y < p[k].Y || (p[i].Y == p[k].Y && p[i].X < p[k].X)) k = i;
      return k;
    }

    /// <summary>Minkowski sum of two convex counter-clockwise polygons by merging edges.</summary>
    static Path64 ConvexSum(Path64 a, Path64 b)
    {
      int n = a.Count, m = b.Count, i0 = LowestIndex(a), j0 = LowestIndex(b), i = 0, j = 0;
      var r = new Path64(n + m);
      while (i < n || j < m)
      {
        var pa = a[(i0 + i) % n]; var pb = b[(j0 + j) % m];
        r.Add(new Point64(pa.X + pb.X, pa.Y + pb.Y));
        if (i >= n) { j++; continue; }
        if (j >= m) { i++; continue; }
        var qa = a[(i0 + i + 1) % n]; var qb = b[(j0 + j + 1) % m];
        Int128 cr = (Int128)(qa.X - pa.X) * (qb.Y - pb.Y) - (Int128)(qa.Y - pa.Y) * (qb.X - pb.X);
        if (cr >= 0) i++;
        if (cr <= 0) j++;
      }
      return r;
    }

    /// <summary>
    /// No-fit region by convex decomposition: union of convex sums A_i + (-B_j).
    /// Slow on curved parts. Used as a fallback, and to cross-check <see cref="NoFit"/> in tests.
    /// </summary>
    public static Paths64 NoFitConvex(List<Path64> a, List<Path64> b)
    {
      var sums = new Paths64(a.Count * b.Count);
      foreach (var q in b)
      {
        var n = Negate(q);
        foreach (var p in a) sums.Add(ConvexSum(p, n));
      }
      return sums.Count == 1 ? sums : Clipper.Union(sums, FillRule.Positive);
    }

    static Path64 Negate(Path64 p)
    {
      var q = new Path64(p.Count);
      foreach (var v in p) q.Add(new Point64(-v.X, -v.Y));
      return q;
    }

    /// <summary>
    /// Rewrites a region as polygons without holes. Each hole is joined to its surroundings by a zero-width
    /// slit along a triangulation edge, which leaves the interior unchanged. <see cref="NoFit"/> needs this.
    /// </summary>
    public static List<Path64> HoleFree(Paths64 region)
    {
      var res = new List<Path64>();
      bool holes = false;
      foreach (var p in region) if (Clipper.Area(p) < 0) holes = true;
      if (!holes) { res.AddRange(region); return res; }

      var loop = new Dictionary<Point64, int>();
      bool clean = true;
      for (int i = 0; i < region.Count; i++) foreach (var v in region[i]) clean &= loop.TryAdd(v, i);
      if (clean && Clipper.Triangulate(region, out Paths64 tris) == TriangulateResult.success)
      {
        var cand = new List<(double len, Point64 a, Point64 b)>();
        foreach (var t in tris)
          for (int k = 0; k < t.Count; k++)
          {
            var a = t[k]; var b = t[(k + 1) % t.Count];
            if (loop.TryGetValue(a, out int la) && loop.TryGetValue(b, out int lb) && la != lb)
              cand.Add((Math.Pow(a.X - b.X, 2) + Math.Pow(a.Y - b.Y, 2), a, b));
          }
        cand.Sort((x, y) => x.len.CompareTo(y.len));
        var root = new int[region.Count];
        for (int i = 0; i < root.Length; i++) root[i] = i;
        int Find(int i) { while (root[i] != i) i = root[i]; return i; }

        var next = new Dictionary<Point64, List<Point64>>();
        void Link(Point64 a, Point64 b) { if (!next.TryGetValue(a, out var l)) next[a] = l = new List<Point64>(2); l.Add(b); }
        int edges = 0;
        foreach (var p in region) for (int k = 0; k < p.Count; k++) { Link(p[k], p[(k + 1) % p.Count]); edges++; }
        foreach (var (_, a, b) in cand)
        {
          int ra = Find(loop[a]), rb = Find(loop[b]);
          if (ra == rb) continue;
          root[ra] = rb; Link(a, b); Link(b, a); edges += 2;
        }
        // Walk the boundary with the interior on the left: leave each vertex by the first edge clockwise
        // from the one we arrived on.
        double area = 0;
        foreach (var start in new List<Point64>(next.Keys))
          while (next[start].Count > 0)
          {
            var path = new Path64();
            Point64 prev = start, cur = next[start][0];
            next[start].RemoveAt(0); path.Add(start); edges--;
            while (true)
            {
              var outs = next[cur];
              if (outs.Count == 0) break;
              int pick = 0;
              if (outs.Count > 1)
              {
                double back = Math.Atan2(prev.Y - cur.Y, prev.X - cur.X), best = double.MaxValue;
                for (int k = 0; k < outs.Count; k++)
                {
                  double turn = back - Math.Atan2(outs[k].Y - cur.Y, outs[k].X - cur.X);
                  while (turn <= 1e-12) turn += 2 * Math.PI;
                  if (turn < best) { best = turn; pick = k; }
                }
              }
              var to = outs[pick]; outs.RemoveAt(pick); edges--;
              path.Add(cur); prev = cur; cur = to;
            }
            if (cur != start) { edges = -1; break; }
            res.Add(path); area += Clipper.Area(path);
          }
        if (edges == 0 && Math.Abs(area - Clipper.Area(region)) < 1 && res.TrueForAll(p => Clipper.Area(p) > 0)) return res;
        res.Clear();
      }
      return ConvexPieces(region);
    }

    static long Cross(long ax, long ay, long bx, long by) => ax * by - ay * bx;

    /// <summary>
    /// No-fit region: every translation of B (relative to A) at which the two interiors overlap.
    /// Built as the convolution of the boundaries of A and -B. Its winding number at an offset counts the
    /// connected pieces of the overlap there, so the region with winding >= 1 is exact, including pockets
    /// where B fits inside A. Inputs must be hole-free (see <see cref="HoleFree"/>).
    /// </summary>
    public static Paths64 NoFit(List<Path64> a, List<Path64> b)
    {
      var loops = new Paths64();
      foreach (var q in b) { var n = Negate(q); foreach (var p in a) Convolve(p, n, loops); }
      return Clipper.Union(loops, FillRule.Positive);
    }

    static void Convolve(Path64 a, Path64 b, Paths64 loops)
    {
      int n = a.Count, m = b.Count;
      // Directed moves between states (i, j) = a[i] + b[j]. Every state has as many moves in as out, so the
      // moves can be linked into closed loops in any order without changing winding numbers.
      var moves = new Dictionary<int, List<int>>(2 * (n + m));
      void Move(int from, int to) { if (!moves.TryGetValue(from, out var l)) moves[from] = l = new List<int>(1); l.Add(to); }

      // Equal directions are resolved as if B were turned by an infinitesimal positive angle.
      for (int j = 0; j < m; j++)
      {
        var b0 = b[(j + m - 1) % m]; var b1 = b[j]; var b2 = b[(j + 1) % m];
        long ux = b1.X - b0.X, uy = b1.Y - b0.Y, vx = b2.X - b1.X, vy = b2.Y - b1.Y;
        long turn = Cross(ux, uy, vx, vy);
        if (turn == 0) continue;
        if (turn < 0) { (ux, vx) = (vx, ux); (uy, vy) = (vy, uy); }
        for (int i = 0; i < n; i++)
        {
          int i2 = i + 1 == n ? 0 : i + 1;
          long dx = a[i2].X - a[i].X, dy = a[i2].Y - a[i].Y;
          if (Cross(ux, uy, dx, dy) > 0 && Cross(dx, dy, vx, vy) >= 0)
          { if (turn > 0) Move(i * m + j, i2 * m + j); else Move(i2 * m + j, i * m + j); }
        }
      }
      for (int i = 0; i < n; i++)
      {
        var a0 = a[(i + n - 1) % n]; var a1 = a[i]; var a2 = a[(i + 1) % n];
        long ux = a1.X - a0.X, uy = a1.Y - a0.Y, vx = a2.X - a1.X, vy = a2.Y - a1.Y;
        long turn = Cross(ux, uy, vx, vy);
        if (turn == 0) continue;
        if (turn < 0) { (ux, vx) = (vx, ux); (uy, vy) = (vy, uy); }
        for (int j = 0; j < m; j++)
        {
          int j2 = j + 1 == m ? 0 : j + 1;
          long dx = b[j2].X - b[j].X, dy = b[j2].Y - b[j].Y;
          if (Cross(ux, uy, dx, dy) >= 0 && Cross(dx, dy, vx, vy) > 0)
          { if (turn > 0) Move(i * m + j, i * m + j2); else Move(i * m + j2, i * m + j); }
        }
      }
      foreach (int start in new List<int>(moves.Keys))
        while (moves[start].Count > 0)
        {
          var path = new Path64();
          int s = start;
          do
          {
            path.Add(new Point64(a[s / m].X + b[s % m].X, a[s / m].Y + b[s % m].Y));
            var l = moves[s];
            int t = l[^1]; l.RemoveAt(l.Count - 1);
            s = t;
          } while (s != start);
          if (path.Count >= 3) loops.Add(path);
        }
    }
  }
}
