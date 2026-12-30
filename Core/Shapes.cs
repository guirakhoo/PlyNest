using System;
using System.Collections.Concurrent;
using System.Collections.Generic;
using Clipper2Lib;

namespace PlyNest.Core
{
  internal sealed class Orientation
  {
    public int Id;
    public Shape Shape = null!;
    public double Angle;
    public int Base, Quarter;
    public List<Path64> Pieces = null!;
    /// <summary>Allowed placement offsets that keep the part inside the sheet margin.</summary>
    public long X0, X1, Y0, Y1;
    /// <summary>Part extents, padded for curve tolerance.</summary>
    public long MinX, MinY, MaxX, MaxY;
    public bool Fits;
  }

  /// <summary>One distinct part geometry. Identical parts share a shape.</summary>
  internal sealed class Shape
  {
    public int Index;
    public PathsD Fine = new();      // solver units, relative to Ref
    public double Area;              // net area, solver units squared
    public double BoundArea;         // area grown by half the spacing, for the lower bound
    public double Size;              // largest bounding dimension
    public Orientation[,] Table = null!; // [base, quarter]
    public List<Orientation> Allowed = new();
    public int AlignedCount;         // first entries of Allowed that are aligned to the sheet
    public int Count;
  }

  /// <summary>Lazily computed no-fit regions, shared by all worker threads.</summary>
  internal sealed class NoFitCache
  {
    readonly ConcurrentDictionary<long, (Paths64 paths, Rect64 box)> _map = new();
    public int Count => _map.Count;

    public (Paths64 paths, Rect64 box) Get(Orientation a, Orientation b)
    {
      long key = ((long)a.Id << 32) | (uint)b.Id;
      if (_map.TryGetValue(key, out var v)) return v;
      Paths64 r;
      if (a.Shape.Index > b.Shape.Index)
        r = Geo.Quarter(Get(b, a).paths, 2);               // N(A,B) = -N(B,A)
      else if (a.Quarter != 0)
      {
        var a0 = a.Shape.Table[a.Base, 0];
        var b0 = b.Shape.Table[b.Base, (b.Quarter - a.Quarter + 4) % 4];
        r = Geo.Quarter(Get(a0, b0).paths, a.Quarter);     // rotate the whole pair
      }
      else r = Geo.NoFit(a.Pieces, b.Pieces);
      v = (r, Clipper.GetBounds(r));
      _map[key] = v;
      return v;
    }
  }

  internal sealed class Problem
  {
    /// <summary>Overlap allowance in solver units, so parts that fit exactly are not rejected by rounding.</summary>
    public const int Eps = 10;

    public readonly NestSettings S;
    public readonly double Scale;
    public readonly long W, H, Margin;
    public readonly double Spacing;
    public readonly double UsableArea;
    public readonly List<Shape> Shapes = new();
    /// <summary>One entry per physical part to place.</summary>
    public readonly List<(int part, int copy, Shape shape, double refX, double refY)> Items = new();
    public readonly List<int> Unfit = new();
    public readonly NoFitCache NoFit = new();
    int _nextId;

    public Problem(IReadOnlyList<NestPart> parts, NestSettings s)
    {
      S = s;
      if (!(s.SheetWidth > 0) || !(s.SheetHeight > 0)) throw new ArgumentException("Sheet size must be positive.");
      if (s.SheetWidth <= 2 * s.Margin || s.SheetHeight <= 2 * s.Margin) throw new ArgumentException("The edge margin leaves no usable sheet.");
      Scale = 1e7 / Math.Max(s.SheetWidth, s.SheetHeight);
      W = (long)Math.Round(s.SheetWidth * Scale);
      H = (long)Math.Round(s.SheetHeight * Scale);
      Margin = (long)Math.Round(s.Margin * Scale);
      Spacing = s.Spacing * Scale;
      UsableArea = (double)(W - 2 * Margin) * (H - 2 * Margin);

      for (int i = 0; i < parts.Count; i++)
      {
        var (sh, rx, ry) = Register(parts[i]);
        if (sh == null) { Unfit.Add(i); continue; }
        for (int c = 0; c < parts[i].Quantity; c++) { Items.Add((i, c, sh, rx, ry)); sh.Count++; }
      }
    }

    (Shape? shape, double rx, double ry) Register(NestPart part)
    {
      var box = Clipper.GetBounds(part.Outer);
      double rx = box.left, ry = box.top;
      PathD ToLocal(PathD p, bool ccw)
      {
        var q = new PathD(p.Count);
        foreach (var v in p) q.Add(new PointD((v.x - rx) * Scale, (v.y - ry) * Scale));
        return Geo.Oriented(Geo.Clean(q, 5.0), ccw);
      }
      var fine = new PathsD { ToLocal(part.Outer, true) };
      if (fine[0].Count < 3) throw new ArgumentException($"Part {part.Name} has no area.");
      if (S.NestInHoles)
        foreach (var h in part.Holes) { var q = ToLocal(h, false); if (q.Count >= 3) fine.Add(q); }

      foreach (var e in Shapes) if (Same(e.Fine, fine, 15)) return (e.Allowed.Count > 0 ? e : null, rx, ry);

      var sh = new Shape { Index = Shapes.Count, Fine = fine, Area = Clipper.Area(fine) };
      Build(sh, part.CurveTolerance * Scale);
      Shapes.Add(sh);
      return (sh.Allowed.Count > 0 ? sh : null, rx, ry);
    }

    static bool Same(PathsD a, PathsD b, double tol)
    {
      if (a.Count != b.Count) return false;
      for (int i = 0; i < a.Count; i++)
      {
        if (a[i].Count != b[i].Count) return false;
        for (int k = 0; k < a[i].Count; k++)
          if (Math.Abs(a[i][k].x - b[i][k].x) > tol || Math.Abs(a[i][k].y - b[i][k].y) > tol) return false;
      }
      return true;
    }

    void Build(Shape sh, double curveTol)
    {
      // Coarsen, then grow by the deviation that introduced, so the solver polygon always covers the true part.
      double dev = 0, tol = 6e-5 * Math.Max(W, H);
      var coarse = new PathsD();
      foreach (var p in sh.Fine) coarse.Add(Geo.Simplify(p, tol, ref dev));
      double grow = Spacing / 2 + dev + curveTol - Eps;

      var c64 = new Paths64();
      foreach (var p in coarse) c64.Add(Geo.Rotate(p, 0));
      var solver = Clipper.InflatePaths(c64, grow, JoinType.Miter, EndType.Polygon, 2.0);
      if (solver.Count == 0) solver = c64;
      var solverD = new PathsD();
      foreach (var p in solver) { var q = new PathD(); foreach (var v in p) q.Add(new PointD(v.X, v.Y)); solverD.Add(q); }

      var f64 = new Paths64();
      foreach (var p in sh.Fine) f64.Add(Geo.Rotate(p, 0));
      sh.BoundArea = Spacing > 0
        ? Clipper.Area(Clipper.InflatePaths(f64, Spacing / 2, JoinType.Round, EndType.Polygon, 2.0, 25))
        : sh.Area;

      var bases = new List<double> { 0 };
      bool all4 = S.Rotation is RotationMode.QuarterTurn or RotationMode.Free;
      if (S.Rotation == RotationMode.Free)
      {
        bases.Clear();
        foreach (double e in LongestEdgeAngles(f64)) AddBase(bases, -e);
        for (int k = 1; k < 6; k++) AddBase(bases, bases[0] + 15 * k);
      }

      var basePieces = Geo.HoleFree(solver);
      var pieceD = new List<PathD>();
      foreach (var p in basePieces) { var q = new PathD(); foreach (var v in p) q.Add(new PointD(v.X, v.Y)); pieceD.Add(q); }

      sh.Table = new Orientation[bases.Count, 4];
      var seen = new List<PathsD>();
      long pad = (long)Math.Ceiling(curveTol);
      for (int b = 0; b < bases.Count; b++)
      {
        var rotated = new Paths64();
        foreach (var p in pieceD) rotated.Add(Geo.Rotate(p, bases[b]));
        for (int q = 0; q < 4; q++)
        {
          double angle = bases[b] + 90 * q;
          var o = new Orientation { Id = _nextId++, Shape = sh, Angle = angle, Base = b, Quarter = q, Pieces = new List<Path64>(Geo.Quarter(rotated, q)) };
          sh.Table[b, q] = o;
          double x0 = double.MaxValue, y0 = x0, x1 = double.MinValue, y1 = x1;
          Geo.SinCos(angle, out double s, out double c);
          var turned = new PathsD();
          foreach (var p in sh.Fine)
          {
            var t = new PathD(p.Count);
            foreach (var v in p)
            {
              double x = c * v.x - s * v.y, y = s * v.x + c * v.y;
              t.Add(new PointD(x, y));
              x0 = Math.Min(x0, x); x1 = Math.Max(x1, x); y0 = Math.Min(y0, y); y1 = Math.Max(y1, y);
            }
            turned.Add(t);
          }
          o.MinX = (long)Math.Round(x0) - pad; o.MaxX = (long)Math.Round(x1) + pad;
          o.MinY = (long)Math.Round(y0) - pad; o.MaxY = (long)Math.Round(y1) + pad;
          o.X0 = Margin - o.MinX; o.X1 = W - Margin - o.MaxX;
          o.Y0 = Margin - o.MinY; o.Y1 = H - Margin - o.MaxY;
          o.Fits = o.X1 - o.X0 >= -Eps && o.Y1 - o.Y0 >= -Eps;
          sh.Size = Math.Max(sh.Size, Math.Max(o.MaxX - o.MinX, o.MaxY - o.MinY));
          bool allowed = all4 || q == 0 || (q == 2 && S.Rotation == RotationMode.HalfTurn);
          if (!allowed || !o.Fits) continue;
          foreach (var t in turned) for (int k = 0; k < t.Count; k++) t[k] = new PointD(t[k].x - x0, t[k].y - y0);
          if (seen.Exists(e => SameCyclic(e, turned, 30))) continue; // symmetric part
          seen.Add(turned);
          sh.Allowed.Add(o);
          if (b == 0) sh.AlignedCount = sh.Allowed.Count;
        }
      }
      if (sh.AlignedCount == 0) sh.AlignedCount = sh.Allowed.Count;
    }

    static void AddBase(List<double> bases, double a)
    {
      a = ((a % 90) + 90) % 90;
      foreach (double b in bases) { double d = Math.Abs(a - b); if (Math.Min(d, 90 - d) < 0.5) return; }
      bases.Add(a);
    }

    /// <summary>Directions of the two longest convex hull edges.</summary>
    static List<double> LongestEdgeAngles(Paths64 f)
    {
      var pts = new List<Point64>(f[0]);
      var h = Geo.Hull(pts);
      var e = new List<(double len, double ang)>();
      for (int i = 0; i < h.Count; i++)
      {
        var a = h[i]; var b = h[(i + 1) % h.Count];
        double dx = b.X - a.X, dy = b.Y - a.Y;
        e.Add((dx * dx + dy * dy, Math.Atan2(dy, dx) * 180 / Math.PI));
      }
      e.Sort((x, y) => y.len.CompareTo(x.len));
      var r = new List<double>();
      for (int i = 0; i < Math.Min(2, e.Count); i++) r.Add(e[i].ang);
      return r;
    }

    static bool SameCyclic(PathsD a, PathsD b, double tol)
    {
      if (a.Count != b.Count) return false;
      for (int i = 0; i < a.Count; i++)
      {
        int n = a[i].Count;
        if (b[i].Count != n) return false;
        bool ok = false;
        for (int s = 0; s < n && !ok; s++)
        {
          ok = true;
          for (int k = 0; k < n && ok; k++)
          {
            var p = a[i][k]; var q = b[i][(k + s) % n];
            ok = Math.Abs(p.x - q.x) <= tol && Math.Abs(p.y - q.y) <= tol;
          }
        }
        if (!ok) return false;
      }
      return true;
    }

    /// <summary>Lower bound on sheet count: area, and sets of parts of which no two can share a sheet.</summary>
    public int LowerBound(System.Threading.CancellationToken ct)
    {
      double sum = 0;
      foreach (var it in Items) sum += it.shape.BoundArea;
      double cap = (W - 2 * Margin + Spacing) * (H - 2 * Margin + Spacing);
      int lb = Items.Count == 0 ? 0 : Math.Max(1, (int)Math.Ceiling(sum / cap - 1e-4));
      if (S.Rotation == RotationMode.Free) return lb; // only sampled angles are searched, so pair tests prove nothing

      var big = new List<Shape>();
      foreach (var s in Shapes) if (s.Count > 0 && s.Area > 0.12 * UsableArea) big.Add(s);
      big.Sort((x, y) => y.Area.CompareTo(x.Area));
      if (big.Count > 40) big.RemoveRange(40, big.Count - 40);
      var sw = System.Diagnostics.Stopwatch.StartNew();
      var clique = new List<Shape>(); int size = 0;
      foreach (var s in big)
      {
        if (ct.IsCancellationRequested || sw.Elapsed.TotalSeconds > 5) break;
        bool ok = true;
        foreach (var c in clique) if (CanShare(c, s)) { ok = false; break; }
        if (!ok) continue;
        clique.Add(s);
        size += s.Count > 1 && !CanShare(s, s) ? s.Count : 1;
      }
      return Math.Max(lb, size);
    }

    bool CanShare(Shape a, Shape b)
    {
      if (a.BoundArea + b.BoundArea > (W - 2 * Margin + Spacing) * (H - 2 * Margin + Spacing) * 1.0001) return false;
      foreach (var oa in a.Allowed)
        foreach (var ob in b.Allowed)
        {
          var rel = RectPath(ob.X0 - oa.X1 - 2 * Eps, ob.Y0 - oa.Y1 - 2 * Eps, ob.X1 - oa.X0 + 2 * Eps, ob.Y1 - oa.Y0 + 2 * Eps);
          var free = Clipper.Difference(new Paths64 { rel }, NoFit.Get(oa, ob).paths, FillRule.NonZero);
          if (free.Count > 0) return true;
        }
      return false;
    }

    public static Path64 RectPath(long x0, long y0, long x1, long y1) =>
      new(4) { new Point64(x0, y0), new Point64(x1, y0), new Point64(x1, y1), new Point64(x0, y1) };
  }
}
