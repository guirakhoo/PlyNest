using System;
using System.Collections.Generic;
using System.Linq;
using Clipper2Lib;

namespace PlyNest.Core
{
  /// <summary>An edge loop of a face that lies parallel to the sheet, seen from above.</summary>
  public sealed class FaceLoop
  {
    public PathD Polygon = new();
    public double Z;
    public bool Inner;
  }

  /// <summary>What to cut from a panel. Indices refer to the face loops passed in; -1 means no exact loop matched.</summary>
  public sealed class PanelCuts
  {
    public PathD Outline = new();
    public int OutlineLoop = -1;
    public List<(PathD polygon, int loop)> Holes = new();
    /// <summary>Loops on the top or bottom face that are not cut through. Depth is NaN when it is not a flat-bottomed pocket.</summary>
    public List<(int loop, bool top, double depth)> Partial = new();
    /// <summary>Separate pieces in the shadow. Anything but 1 is not a single panel.</summary>
    public int Pieces;
  }

  public static class Panel
  {
    /// <summary>
    /// Finds the outline and through-holes of a panel from its shadow (the union of its projected mesh), then
    /// swaps each shadow loop for the exact face loop it matches. Pockets do not show in the shadow, so they are
    /// never mistaken for holes; bevels and rabbets resolve to the widest outline.
    /// </summary>
    public static PanelCuts Classify(IReadOnlyList<(PointD a, PointD b, PointD c)> triangles, IReadOnlyList<FaceLoop> loops,
      double zBottom, double zTop, double tol)
    {
      double k = 200 / tol; // solver units per model unit
      long R(double v) => (long)Math.Round(v * k);
      Path64 To64(PathD p) { var q = new Path64(p.Count); foreach (var v in p) q.Add(new Point64(R(v.x), R(v.y))); return q; }

      var tri = new Paths64(triangles.Count);
      foreach (var (a, b, c) in triangles)
      {
        var t = new Path64(3) { new Point64(R(a.x), R(a.y)), new Point64(R(b.x), R(b.y)), new Point64(R(c.x), R(c.y)) };
        double area = Clipper.Area(t);
        if (area == 0) continue;
        if (area < 0) t.Reverse();
        tri.Add(t);
      }
      // Close hairline cracks between separately meshed faces before reading off the loops.
      var shadow = Clipper.Union(tri, FillRule.NonZero);
      shadow = Clipper.InflatePaths(shadow, 100, JoinType.Miter, EndType.Polygon);
      shadow = Clipper.InflatePaths(shadow, -100, JoinType.Miter, EndType.Polygon);

      var polys = loops.Select(l => To64(l.Polygon)).ToList();
      var used = new bool[loops.Count];
      var result = new PanelCuts();
      int Match(Path64 s)
      {
        double bestD = double.MaxValue; int best = -1;
        double limit = Perimeter(s) * 4 * tol * k, area = Math.Abs(Clipper.Area(s));
        for (int i = 0; i < polys.Count; i++)
        {
          if (Math.Abs(Math.Abs(Clipper.Area(polys[i])) - area) > limit) continue;
          double d = Clipper.Area(Clipper.Xor(new Paths64 { s }, new Paths64 { polys[i] }, FillRule.NonZero));
          if (d > limit) continue;
          used[i] = true; // the same edge usually appears on both faces
          if (d < bestD) { bestD = d; best = i; }
        }
        return best;
      }

      double bestArea = 0;
      foreach (var s in shadow)
      {
        double area = Clipper.Area(s);
        if (Math.Abs(area) < Perimeter(s) * 2 * tol * k) continue; // sliver
        int m = Match(s);
        var poly = m >= 0 ? loops[m].Polygon : FromInt(s, k);
        if (area > 0)
        {
          result.Pieces++;
          if (area > bestArea) { bestArea = area; result.Outline = poly; result.OutlineLoop = m; }
        }
        else result.Holes.Add((poly, m));
      }

      for (int i = 0; i < loops.Count; i++)
      {
        if (used[i]) continue;
        bool top = Math.Abs(loops[i].Z - zTop) <= 2 * tol, bottom = Math.Abs(loops[i].Z - zBottom) <= 2 * tol;
        if (!top && !bottom) continue;
        double depth = double.NaN, area = Math.Abs(Clipper.Area(polys[i])), limit = Perimeter(polys[i]) * 4 * tol * k;
        for (int j = 0; j < loops.Count && loops[i].Inner; j++)
        {
          double dz = top ? zTop - loops[j].Z : loops[j].Z - zBottom;
          if (loops[j].Inner || dz <= 2 * tol || dz >= zTop - zBottom - 2 * tol) continue;
          if (Math.Abs(Math.Abs(Clipper.Area(polys[j])) - area) > limit) continue;
          if (Clipper.Area(Clipper.Xor(new Paths64 { polys[i] }, new Paths64 { polys[j] }, FillRule.NonZero)) <= limit) { depth = dz; break; }
        }
        result.Partial.Add((i, top, depth));
      }
      return result;
    }

    static PathD FromInt(Path64 p, double k)
    {
      double dev = 0;
      var q = new PathD(p.Count);
      foreach (var v in p) q.Add(new PointD(v.X / k, v.Y / k));
      return Geo.Simplify(q, 20 / k, ref dev);
    }

    static double Perimeter(Path64 p)
    {
      double s = 0;
      for (int i = 0; i < p.Count; i++)
      {
        var a = p[i]; var b = p[(i + 1) % p.Count];
        s += Math.Sqrt(Math.Pow((double)a.X - b.X, 2) + Math.Pow((double)a.Y - b.Y, 2));
      }
      return s;
    }

    /// <summary>Rotation in degrees that puts the long side of the smallest enclosing rectangle along X.</summary>
    public static double LongSideAngle(PathD outline)
    {
      var b = Clipper.GetBounds(outline);
      double k = 1e6 / Math.Max(b.Width, b.Height);
      var pts = outline.Select(v => new Point64((v.x - b.left) * k, (v.y - b.top) * k)).ToList();
      var h = Geo.Hull(pts);
      double best = double.MaxValue, angle = 0;
      for (int i = 0; i < h.Count; i++)
      {
        var p = h[i]; var q = h[(i + 1) % h.Count];
        double dx = q.X - p.X, dy = q.Y - p.Y, len = Math.Sqrt(dx * dx + dy * dy);
        if (len == 0) continue;
        dx /= len; dy /= len;
        double u0 = double.MaxValue, u1 = double.MinValue, v0 = u0, v1 = u1;
        foreach (var w in h)
        {
          double u = w.X * dx + w.Y * dy, v = -w.X * dy + w.Y * dx;
          u0 = Math.Min(u0, u); u1 = Math.Max(u1, u); v0 = Math.Min(v0, v); v1 = Math.Max(v1, v);
        }
        double area = (u1 - u0) * (v1 - v0);
        if (area >= best * (1 - 1e-6)) continue;
        best = area;
        angle = -Math.Atan2(dy, dx) * 180 / Math.PI + (v1 - v0 > (u1 - u0) * (1 + 1e-9) ? 90 : 0);
      }
      angle %= 180;
      if (angle > 90) angle -= 180;
      if (angle <= -90) angle += 180;
      return Math.Abs(angle) < 1e-7 ? 0 : angle;
    }
  }

  /// <summary>Sorts loose closed curves into parts by nesting depth.</summary>
  public static class Grouping
  {
    public sealed class Part { public int Outer; public List<int> Holes = new(); }

    /// <param name="duplicates">Curves that repeat an earlier one; dropped.</param>
    /// <param name="crossing">Pairs of curves that partly overlap, which usually means a drawing error.</param>
    public static List<Part> Group(IReadOnlyList<PathD> loops, double tol, List<int> duplicates, List<(int, int)> crossing)
    {
      double k = 100 / tol;
      int n = loops.Count;
      var p = new Paths64(n); var area = new double[n]; var box = new Rect64[n];
      for (int i = 0; i < n; i++)
      {
        var q = new Path64(loops[i].Count);
        foreach (var v in loops[i]) q.Add(new Point64(Math.Round(v.x * k), Math.Round(v.y * k)));
        p.Add(q); area[i] = Math.Abs(Clipper.Area(q)); box[i] = Clipper.GetBounds(q);
      }
      var order = Enumerable.Range(0, n).OrderByDescending(i => area[i]).ThenBy(i => i).ToList();
      var kept = new List<int>(); var parent = new int[n]; var depth = new int[n];
      foreach (int i in order)
      {
        parent[i] = -1;
        bool dup = false;
        double slack = 0;
        for (int v = 0; v < p[i].Count; v++) { var a = p[i][v]; var b = p[i][(v + 1) % p[i].Count]; slack += Math.Sqrt(Math.Pow((double)a.X - b.X, 2) + Math.Pow((double)a.Y - b.Y, 2)); }
        slack *= 2 * tol * k;
        foreach (int j in kept)
        {
          if (box[i].left > box[j].right || box[j].left > box[i].right || box[i].top > box[j].bottom || box[j].top > box[i].bottom) continue;
          double common = Clipper.Area(Clipper.Intersect(new Paths64 { p[i] }, new Paths64 { p[j] }, FillRule.NonZero));
          if (common <= slack) continue;                            // apart or touching
          if (common < area[i] - slack) { crossing.Add((j, i)); continue; }
          if (area[j] - area[i] <= slack) { dup = true; break; }
          if (parent[i] < 0 || area[j] <= area[parent[i]]) parent[i] = j; // kept runs large to small
        }
        if (dup) { duplicates.Add(i); continue; }
        depth[i] = parent[i] < 0 ? 0 : depth[parent[i]] + 1;
        kept.Add(i);
      }
      var parts = new Dictionary<int, Part>();
      foreach (int i in kept) if (depth[i] % 2 == 0) parts[i] = new Part { Outer = i };
      foreach (int i in kept) if (depth[i] % 2 == 1) parts[parent[i]].Holes.Add(i);
      return parts.Values.OrderBy(q => q.Outer).ToList();
    }
  }
}
