using System;
using System.Collections.Generic;
using Clipper2Lib;
using PlyNest.Core;
using Rhino.Geometry;

namespace PlyNest
{
  /// <summary>Turns a panel modelled anywhere in space into flat cut curves.</summary>
  internal static class PanelReader
  {
    sealed class Reading
    {
      public PanelCuts Cuts = null!;
      public List<Curve> Curves = new();
      public double Thickness;
      public bool Curved;
      public int Under, Over;
    }

    public static FlatPart? Read(Brep source, string name, double docTol, double angTol, double chordTol, out string? problem, out string? warning)
    {
      problem = warning = null;
      var brep = source.DuplicateBrep();
      brep.MergeCoplanarFaces(docTol, angTol);

      // The largest planar face sets the sheet plane.
      double bestArea = 0;
      Vector3d normal = Vector3d.Unset; Point3d origin = Point3d.Origin;
      foreach (var face in brep.Faces)
      {
        if (!face.TryGetPlane(out Plane plane, docTol)) continue;
        double area = FaceArea(face, chordTol);
        if (area <= bestArea) continue;
        bestArea = area; normal = plane.Normal; origin = plane.Origin;
      }
      if (bestArea <= 0) { problem = "has no planar face"; return null; }

      // Put that face on top. Which side of the solid it is on is measured, not read from face orientation.
      // Every step below is a rotation or a move, so parts are never mirrored.
      double Height(Vector3d n, out double z)
      {
        var frame = new Plane(origin, n);
        var box = brep.GetBoundingBox(frame);
        z = box.Max.Z; // the face itself is at z = 0 in this frame
        return box.Max.Z - box.Min.Z;
      }
      double thickness = Height(normal, out double above);
      if (thickness <= 2 * docTol)
      {
        if (normal.Z < -1e-9) normal = -normal;      // a bare surface: keep the view from above
      }
      else if (above > thickness * 0.5) normal = -normal;

      var r = Interpret(brep, origin, normal, docTol, angTol, chordTol, out problem);
      if (r == null) return null;
      if (r.Under > r.Over)
      {
        var f = Interpret(brep, origin, -normal, docTol, angTol, chordTol, out _);
        if (f != null) r = f;
      }
      if (r.Cuts.Pieces != 1) { problem = r.Cuts.Pieces == 0 ? "has no flat outline" : $"is {r.Cuts.Pieces} separate pieces; explode it first"; return null; }

      var notes = new List<string>();
      if (r.Under > 0 && r.Over > 0) notes.Add("has pockets on both sides");
      int approx = r.Cuts.OutlineLoop < 0 ? 1 : 0;
      foreach (var h in r.Cuts.Holes) if (h.loop < 0) approx++;
      if (approx > 0) notes.Add("has an edge that is not square to its face, so its cut line is a polyline of the full silhouette");
      if (notes.Count > 0) warning = string.Join("; ", notes);

      var part = new FlatPart { Thickness = r.Thickness, SourceCenter = source.GetBoundingBox(true).Center };
      part.Nest.Name = name;
      double angle = Panel.LongSideAngle(r.Cuts.Outline);
      var turn = Transform.Rotation(angle * Math.PI / 180, Vector3d.ZAxis, Point3d.Origin);
      PathD Turn(PathD p)
      {
        Geo.SinCos(angle, out double s, out double c);
        var q = new PathD(p.Count);
        foreach (var v in p) q.Add(new PointD(c * v.x - s * v.y, s * v.x + c * v.y));
        return q;
      }
      void Add(int loop, PathD polygon, Role role, string? note)
      {
        Curve c = loop >= 0 ? r.Curves[loop].DuplicateCurve() : Tessellate.ToCurve(polygon);
        c.Transform(turn);
        part.Items.Add(new FlatItem { Geometry = c, Role = role, Note = note });
      }

      part.Nest.Outer = Turn(r.Cuts.Outline);
      part.Nest.CurveTolerance = r.Curved || approx > 0 ? chordTol : 0;
      Add(r.Cuts.OutlineLoop, r.Cuts.Outline, Role.Cut, null);
      foreach (var (polygon, loop) in r.Cuts.Holes) { part.Nest.Holes.Add(Turn(polygon)); Add(loop, polygon, Role.Cut, null); }
      foreach (var (loop, top, depth) in r.Cuts.Partial)
        Add(loop, new PathD(), top ? Role.Pocket : Role.PocketUnderside, double.IsNaN(depth) ? null : $"depth {depth:0.####}");
      return part;
    }

    /// <summary>Lays the panel flat with the given direction up and classifies its edges.</summary>
    static Reading? Interpret(Brep brep, Point3d origin, Vector3d up, double docTol, double angTol, double chordTol, out string? problem)
    {
      problem = null;
      var flat = brep.DuplicateBrep();
      if (!flat.Transform(Transform.PlaneToPlane(new Plane(origin, up), Plane.WorldXY))) { problem = "could not be laid flat"; return null; }
      var box = flat.GetBoundingBox(true);
      double z0 = box.Min.Z, z1 = box.Max.Z;
      var r = new Reading { Thickness = z1 - z0 };

      var loops = new List<FaceLoop>();
      foreach (var face in flat.Faces)
      {
        if (!face.TryGetPlane(out Plane p, docTol) || Math.Abs(p.Normal.Z) < Math.Cos(Math.Max(angTol, 1e-4))) continue;
        foreach (var loop in face.Loops)
        {
          if (loop.LoopType != BrepLoopType.Outer && loop.LoopType != BrepLoopType.Inner) continue;
          var c = loop.To3dCurve();
          if (c == null) continue;
          double z = c.PointAtStart.Z;
          c = c.Simplify(CurveSimplifyOptions.All, docTol * 0.1, angTol) ?? c; // arcs and lines where possible
          c.Transform(Transform.Translation(0, 0, -z)); // a move, so arcs stay arcs
          var pts = Tessellate.Closed(c, chordTol, out bool curved);
          if (pts.Count < 3) continue;
          r.Curved |= curved;
          r.Curves.Add(c);
          loops.Add(new FaceLoop { Polygon = Tessellate.ToPath(pts), Z = z, Inner = loop.LoopType == BrepLoopType.Inner });
        }
      }

      var settings = new MeshingParameters(MeshingParameters.Default) { Tolerance = chordTol, SimplePlanes = true, JaggedSeams = false, RefineGrid = true };
      var meshes = Mesh.CreateFromBrep(flat, settings);
      if (meshes == null || meshes.Length == 0) { problem = "could not be meshed"; return null; }
      var triangles = new List<(PointD, PointD, PointD)>();
      foreach (var m in meshes)
      {
        PointD P(int i) { var v = m.Vertices.Point3dAt(i); return new PointD(v.X, v.Y); }
        foreach (var f in m.Faces)
        {
          triangles.Add((P(f.A), P(f.B), P(f.C)));
          if (f.IsQuad) triangles.Add((P(f.A), P(f.C), P(f.D)));
        }
      }
      r.Cuts = Panel.Classify(triangles, loops, z0, z1, Math.Max(chordTol, docTol));
      foreach (var q in r.Cuts.Partial) if (q.top) r.Over++; else r.Under++;
      return r;
    }

    /// <summary>Net area of a planar face from its boundary loops.</summary>
    static double FaceArea(BrepFace face, double tol)
    {
      double sum = 0;
      foreach (var loop in face.Loops)
      {
        var c = loop.To3dCurve();
        if (c == null) continue;
        var p = Tessellate.Closed(c, tol, out _);
        var n = Vector3d.Zero;
        for (int i = 1; i + 1 < p.Count; i++) n += Vector3d.CrossProduct(p[i] - p[0], p[i + 1] - p[0]);
        sum += (loop.LoopType == BrepLoopType.Inner ? -0.5 : 0.5) * n.Length;
      }
      return sum;
    }
  }
}
