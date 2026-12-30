using System;
using System.Collections.Generic;
using System.Drawing;
using PlyNest.Core;
using Rhino;
using Rhino.DocObjects;
using Rhino.Geometry;

namespace PlyNest
{
  /// <summary>Draws finished sheets into the document. The selected objects are left untouched.</summary>
  internal sealed class SheetWriter
  {
    const string Root = "PlyNest";
    const string Tag = "PlyNest";
    readonly RhinoDoc _doc;
    readonly NestSettings _s;
    readonly int _sheet, _cut, _pocket, _under, _label, _id;

    public SheetWriter(RhinoDoc doc, NestSettings s)
    {
      _doc = doc; _s = s;
      _sheet = LayerIndex("Sheet", Color.Gray);
      _cut = LayerIndex("Cut", Color.Red);
      _pocket = LayerIndex("Pocket", Color.Blue);
      _under = LayerIndex("Pocket underside", Color.DarkOrange);
      _label = LayerIndex("Labels", Color.DarkGreen);
      _id = LayerIndex("Part IDs", Color.DarkGreen);
    }

    int LayerIndex(string name, Color color)
    {
      int root = _doc.Layers.FindByFullPath(Root, RhinoMath.UnsetIntIndex);
      if (root < 0) root = _doc.Layers.Add(new Layer { Name = Root });
      int i = _doc.Layers.FindByFullPath(Root + ModelComponent.NamePathSeparator + name, RhinoMath.UnsetIntIndex);
      return i >= 0 ? i : _doc.Layers.Add(new Layer { Name = name, Color = color, ParentLayerId = _doc.Layers[root].Id });
    }

    ObjectAttributes On(int layer, string? name = null)
    {
      var a = new ObjectAttributes { LayerIndex = layer };
      if (name != null) a.Name = name;
      return a;
    }

    public void Write(IReadOnlyList<FlatPart> parts, NestResult result, Point3d corner, string heading)
    {
      double w = _s.SheetWidth, h = _s.SheetHeight, step = w * 1.1;
      for (int j = 0; j < result.SheetCount; j++)
      {
        var o = new Point3d(corner.X + j * step, corner.Y, 0);
        var frame = new Rectangle3d(new Plane(o, Vector3d.ZAxis), w, h);
        _doc.Objects.AddCurve(frame.ToNurbsCurve(), On(_sheet, $"Sheet {j + 1}"));
        string text = $"{heading}Sheet {j + 1} of {result.SheetCount}, {result.Utilization[j]:P0} used";
        AddTitle(text, new Point3d(o.X, o.Y + h * 1.02, 0), h * 0.03);
      }
      foreach (var p in result.Placements)
      {
        var part = parts[p.Part];
        var o = new Vector3d(corner.X + p.Sheet * step, corner.Y, 0);
        var xform = Transform.Translation(o + new Vector3d(p.X, p.Y, 0))
          * Transform.Rotation(p.AngleDegrees * Math.PI / 180, Vector3d.ZAxis, Point3d.Origin)
          * Transform.Translation(-p.RefX, -p.RefY, 0);
        var ids = new List<Guid>();
        foreach (var item in part.Items)
        {
          var g = item.Geometry.Duplicate();
          if (!g.Transform(xform)) throw new InvalidOperationException($"{part.Nest.Name}: could not move an object onto its sheet.");
          ObjectAttributes a;
          if (item.Role == Role.Original)
          {
            a = item.Attributes!.Duplicate();
            a.ObjectId = Guid.Empty;
            a.RemoveFromAllGroups();
          }
          else a = On(item.Role == Role.Cut ? _cut : item.Role == Role.Pocket ? _pocket : _under,
            item.Note == null ? part.Nest.Name : $"{part.Nest.Name}, {item.Note}");
          a.SetUserString("PlyNest.Source", part.SourceId.ToString());
          var id = _doc.Objects.Add(g, a);
          if (id == Guid.Empty) throw new InvalidOperationException($"{part.Nest.Name}: Rhino refused an object.");
          ids.Add(id);
        }
        var mid = LabelPoint(part);
        mid.Transform(xform);
        ids.Add(_doc.Objects.AddTextDot(part.Nest.Name, mid, On(_label)));
        ids.RemoveAll(q => q == Guid.Empty);
        _doc.Groups.Add(ids);
      }
    }

    /// <summary>
    /// Sheet title at a true model height. The file's annotation style is overridden, because its scale
    /// (often 48 or 96 in files set up for printing) would otherwise multiply the height.
    /// </summary>
    void AddTitle(string text, Point3d at, double height)
    {
      var e = TextEntity.Create(text, new Plane(at, Vector3d.ZAxis), _doc.DimStyles.Current, false, 0, 0);
      if (e == null) return;
      e.Font = Rhino.DocObjects.Font.FromQuartetProperties("Arial", false, false) ?? e.Font;
      e.Justification = TextJustification.BottomLeft;
      e.DimensionScale = 1;
      e.TextHeight = height;
      _doc.Objects.AddText(e, On(_label));
    }

    readonly Dictionary<FlatPart, Point3d> _labelPoints = new();

    /// <summary>A spot well inside the material, so labels stay off holes, notches and neighbouring parts.</summary>
    Point3d LabelPoint(FlatPart part)
    {
      if (_labelPoints.TryGetValue(part, out var known)) return known;
      var loops = new List<Clipper2Lib.PathD> { part.Nest.Outer };
      loops.AddRange(part.Nest.Holes);
      var box = Clipper2Lib.Clipper.GetBounds(part.Nest.Outer);
      double cx = 0.5 * (box.left + box.right), cy = 0.5 * (box.top + box.bottom);
      var best = new Point3d(cx, cy, 0);
      double bestScore = double.MinValue;
      const int n = 24;
      for (int i = 0; i <= n; i++)
        for (int j = 0; j <= n; j++)
        {
          double x = box.left + box.Width * i / n, y = box.top + box.Height * j / n, near = double.MaxValue;
          bool inside = false; // even-odd over all loops: in the outline and not in a hole
          foreach (var l in loops)
            for (int a = 0, b = l.Count - 1; a < l.Count; b = a++)
            {
              double ax = l[a].x, ay = l[a].y, dx = l[b].x - ax, dy = l[b].y - ay;
              if (ay > y != l[b].y > y && x < dx * (y - ay) / dy + ax) inside = !inside;
              double len = dx * dx + dy * dy, u = len > 0 ? Math.Clamp(((x - ax) * dx + (y - ay) * dy) / len, 0, 1) : 0;
              near = Math.Min(near, Math.Sqrt(Math.Pow(x - ax - u * dx, 2) + Math.Pow(y - ay - u * dy, 2)));
            }
          if (!inside) continue;
          double score = near - 0.05 * Math.Sqrt((x - cx) * (x - cx) + (y - cy) * (y - cy)); // central, all else equal
          if (score > bestScore) { bestScore = score; best = new Point3d(x, y, 0); }
        }
      return _labelPoints[part] = best;
    }

    /// <summary>Puts each panel's ID on the 3D model, replacing the IDs from earlier runs.</summary>
    public void LabelModel(IEnumerable<FlatPart> parts)
    {
      foreach (var old in _doc.Objects.FindByLayer(_doc.Layers[_id]) ?? Array.Empty<RhinoObject>())
        if (old.Attributes.GetUserString(Tag) == "id") _doc.Objects.Delete(old, true);
      foreach (var p in parts)
      {
        if (!p.SourceCenter.IsValid) continue;
        var a = On(_id);
        a.SetUserString(Tag, "id");
        _doc.Objects.AddTextDot(p.Nest.Name, p.SourceCenter, a);
      }
    }
  }
}
