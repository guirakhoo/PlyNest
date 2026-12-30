using System;
using System.Collections.Generic;
using Clipper2Lib;
using PlyNest.Core;
using Rhino.DocObjects;
using Rhino.Geometry;

namespace PlyNest
{
  internal enum Role { Cut, Pocket, PocketUnderside, Original }

  /// <summary>Something that travels with a part: a cut curve, a pocket edge, or the user's own marks.</summary>
  internal sealed class FlatItem
  {
    public GeometryBase Geometry = null!;
    public Role Role;
    public string? Note;
    /// <summary>Attributes to keep, for objects that were already flat drawings.</summary>
    public ObjectAttributes? Attributes;
  }

  /// <summary>A part lying in the World XY plane at z = 0, ready to nest.</summary>
  internal sealed class FlatPart
  {
    public NestPart Nest = new();
    public List<FlatItem> Items = new();
    /// <summary>Panel thickness, or 0 for flat curves.</summary>
    public double Thickness;
    public Guid SourceId;
    /// <summary>Where to label the original panel. Unset for flat curves.</summary>
    public Point3d SourceCenter = Point3d.Unset;
  }

  internal static class Tessellate
  {
    /// <summary>
    /// Polygon through a closed curve. Lines contribute only their ends, so straight-sided parts are exact;
    /// everything else is split until the chord error is below tol.
    /// </summary>
    public static List<Point3d> Closed(Curve curve, double tol, out bool curved)
    {
      curved = false;
      var pts = new List<Point3d>();
      if (curve.TryGetPolyline(out Polyline pl)) pts.AddRange(pl);
      else
      {
        var segments = curve.DuplicateSegments();
        if (segments == null || segments.Length == 0) segments = new[] { curve };
        foreach (var s in segments)
        {
          if (s.TryGetPolyline(out Polyline sp)) { pts.AddRange(sp); continue; }
          if (s.IsLinear(tol * 0.1)) { pts.Add(s.PointAtStart); pts.Add(s.PointAtEnd); continue; }
          curved = true;
          const int start = 8;
          var d = s.Domain;
          for (int i = 0; i < start; i++)
          {
            double t0 = d.ParameterAt(i / (double)start), t1 = d.ParameterAt((i + 1) / (double)start);
            Point3d p0 = s.PointAt(t0), p1 = s.PointAt(t1);
            pts.Add(p0);
            Split(s, t0, t1, p0, p1, tol, 0, pts);
          }
          pts.Add(s.PointAtEnd);
        }
      }
      for (int i = pts.Count - 1; i > 0; i--) if (pts[i].DistanceTo(pts[i - 1]) < tol * 0.01) pts.RemoveAt(i);
      if (pts.Count > 1 && pts[0].DistanceTo(pts[^1]) < Math.Max(tol, 1e-9)) pts.RemoveAt(pts.Count - 1);
      return pts;
    }

    static void Split(Curve c, double t0, double t1, Point3d p0, Point3d p1, double tol, int depth, List<Point3d> pts)
    {
      if (depth > 12) return;
      var chord = new Line(p0, p1);
      double err = 0;
      for (int k = 1; k < 4; k++) err = Math.Max(err, chord.DistanceTo(c.PointAt(t0 + (t1 - t0) * k / 4.0), true));
      if (err <= tol) return;
      double tm = 0.5 * (t0 + t1);
      var m = c.PointAt(tm);
      Split(c, t0, tm, p0, m, tol, depth + 1, pts);
      pts.Add(m);
      Split(c, tm, t1, m, p1, tol, depth + 1, pts);
    }

    public static PathD ToPath(List<Point3d> pts)
    {
      var p = new PathD(pts.Count);
      foreach (var q in pts) p.Add(new PointD(q.X, q.Y));
      return p;
    }

    public static PolylineCurve ToCurve(PathD p)
    {
      var pl = new Polyline(p.Count + 1);
      foreach (var v in p) pl.Add(v.x, v.y, 0);
      pl.Add(p[0].x, p[0].y, 0);
      return new PolylineCurve(pl);
    }
  }
}
