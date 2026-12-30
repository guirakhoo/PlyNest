using System;
using System.Collections.Generic;
using Clipper2Lib;

namespace PlyNest.Core
{
  /// <summary>
  /// Checks a finished layout from the source polygons and placements alone. Shares nothing with the solver's
  /// no-fit regions, so a solver bug cannot hide itself.
  /// </summary>
  public static class Validator
  {
    public static List<string> Check(IReadOnlyList<NestPart> parts, NestSettings s, NestResult r)
    {
      var errors = new List<string>();
      double scale = 1e7 / Math.Max(s.SheetWidth, s.SheetHeight);
      double tol = 5e-6 * Math.Max(s.SheetWidth, s.SheetHeight); // about 0.0005 in on a 96 in sheet
      var seen = new HashSet<(int, int)>();
      var bySheet = new Dictionary<int, List<(Placement p, Paths64 g, Rect64 b)>>();
      foreach (var p in r.Placements)
      {
        if (!seen.Add((p.Part, p.Copy))) errors.Add($"{parts[p.Part].Name} copy {p.Copy + 1} placed twice");
        var g = new Paths64();
        void Add(PathD src, bool ccw)
        {
          var q = new Path64();
          foreach (var v in Geo.Oriented(src, ccw)) { var m = p.Map(v); q.Add(new Point64(Math.Round(m.x * scale), Math.Round(m.y * scale))); }
          g.Add(q);
        }
        Add(parts[p.Part].Outer, true);
        if (s.NestInHoles) foreach (var h in parts[p.Part].Holes) Add(h, false);
        var b = Clipper.GetBounds(g);
        double m0 = (s.Margin - tol) * scale;
        if (b.left < m0 || b.top < m0 || b.right > s.SheetWidth * scale - m0 || b.bottom > s.SheetHeight * scale - m0)
          errors.Add($"{parts[p.Part].Name} crosses the edge margin on sheet {p.Sheet + 1}");
        if (!bySheet.TryGetValue(p.Sheet, out var list)) bySheet[p.Sheet] = list = new();
        list.Add((p, g, b));
      }
      int expected = 0;
      for (int i = 0; i < parts.Count; i++) if (!r.Unfit.Contains(i)) expected += parts[i].Quantity;
      if (seen.Count != expected) errors.Add($"{expected - seen.Count} part(s) missing from the layout");

      double gap = (s.Spacing - tol) * scale;
      long reach = (long)Math.Ceiling(Math.Max(0, gap));
      foreach (var kv in bySheet)
      {
        var l = kv.Value;
        for (int i = 0; i < l.Count; i++)
        {
          Paths64? grown = null;
          for (int j = 0; j < l.Count; j++)
          {
            if (j <= i) continue;
            if (l[i].b.left - reach >= l[j].b.right || l[j].b.left >= l[i].b.right + reach ||
                l[i].b.top - reach >= l[j].b.bottom || l[j].b.top >= l[i].b.bottom + reach) continue;
            // With zero spacing, parts may touch: shrink both by half the tolerance and look for real overlap.
            double da = gap > 0 ? gap : -0.5 * tol * scale, db = gap > 0 ? 0 : da;
            grown ??= Clipper.InflatePaths(l[i].g, da, JoinType.Round, EndType.Polygon, 2.0, 0.05 * tol * scale);
            var other = db == 0 ? l[j].g : Clipper.InflatePaths(l[j].g, db, JoinType.Miter, EndType.Polygon, 2.0);
            if (Clipper.Area(Clipper.Intersect(grown, other, FillRule.NonZero)) > 1)
              errors.Add($"{parts[l[i].p.Part].Name} and {parts[l[j].p.Part].Name} are closer than the spacing on sheet {kv.Key + 1}");
          }
        }
      }
      return errors;
    }
  }
}
