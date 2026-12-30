using System;
using System.Collections.Generic;
using System.Linq;
using Clipper2Lib;
using PlyNest.Core;
using Rhino.DocObjects;
using Rhino.Geometry;

namespace PlyNest
{
  /// <summary>Groups flat drawings into parts: outlines, the holes inside them, and any marks that ride along.</summary>
  internal static class CurveReader
  {
    public static List<FlatPart> Read(List<RhinoObject> objects, double docTol, double chordTol, List<string> warnings)
    {
      var closed = new List<(RhinoObject obj, Curve curve, PathD poly, bool curved)>();
      var riders = new List<(RhinoObject obj, GeometryBase geometry, Point3d at)>();
      int tilted = 0;
      foreach (var o in objects)
      {
        var g = o.Geometry.Duplicate();
        if (g is Curve c)
        {
          if (!c.IsClosed) c.MakeClosed(docTol);
          var box = c.GetBoundingBox(true);
          if (c.IsClosed)
          {
            if (box.Max.Z - box.Min.Z > docTol) { tilted++; continue; }
            var pts = Tessellate.Closed(c, chordTol, out bool curved);
            if (pts.Count >= 3) { Flatten(c, box.Min.Z); closed.Add((o, c, Tessellate.ToPath(pts), curved)); continue; }
          }
          riders.Add((o, c, c.PointAtNormalizedLength(0.5)));
        }
        else riders.Add((o, g, g.GetBoundingBox(true).Center));
      }
      if (tilted > 0) warnings.Add($"{tilted} closed curve(s) skipped: not flat and parallel to World XY.");

      var duplicates = new List<int>(); var crossing = new List<(int, int)>();
      var groups = Grouping.Group(closed.Select(q => q.poly).ToList(), Math.Max(docTol, chordTol), duplicates, crossing);
      if (duplicates.Count > 0) warnings.Add($"{duplicates.Count} duplicate curve(s) ignored.");
      if (crossing.Count > 0) warnings.Add($"{crossing.Count} pair(s) of closed curves cross each other. Each was treated as its own part; check them.");

      var parts = new List<FlatPart>();
      foreach (var g in groups)
      {
        var outer = closed[g.Outer];
        var part = new FlatPart { SourceId = outer.obj.Id };
        part.Nest.Name = outer.obj.Attributes.Name ?? "";
        part.Nest.Outer = outer.poly;
        bool curved = outer.curved;
        part.Items.Add(new FlatItem { Geometry = outer.curve, Role = Role.Original, Attributes = outer.obj.Attributes });
        foreach (int h in g.Holes)
        {
          part.Nest.Holes.Add(closed[h].poly);
          curved |= closed[h].curved;
          part.Items.Add(new FlatItem { Geometry = closed[h].curve, Role = Role.Original, Attributes = closed[h].obj.Attributes });
        }
        part.Nest.CurveTolerance = curved ? chordTol : 0;
        parts.Add(part);
      }

      int loose = 0;
      foreach (var (obj, geometry, at) in riders)
      {
        // The smallest outline that contains the mark owns it.
        FlatPart? owner = null; double area = double.MaxValue;
        foreach (var p in parts)
        {
          double a = Math.Abs(Clipper.Area(p.Nest.Outer));
          if (a < area && Inside(p.Nest.Outer, at)) { owner = p; area = a; }
        }
        if (owner == null) { loose++; continue; }
        Flatten(geometry, at.Z);
        owner.Items.Add(new FlatItem { Geometry = geometry, Role = Role.Original, Attributes = obj.Attributes });
      }
      if (loose > 0) warnings.Add($"{loose} open curve(s) or mark(s) skipped: not inside any closed outline.");
      return parts;
    }

    static void Flatten(GeometryBase g, double z) { if (z != 0) g.Transform(Transform.Translation(0, 0, -z)); }

    static bool Inside(PathD poly, Point3d p)
    {
      bool inside = false;
      for (int i = 0, j = poly.Count - 1; i < poly.Count; j = i++)
        if (poly[i].y > p.Y != poly[j].y > p.Y &&
            p.X < (poly[j].x - poly[i].x) * (p.Y - poly[i].y) / (poly[j].y - poly[i].y) + poly[i].x) inside = !inside;
      return inside;
    }
  }
}
