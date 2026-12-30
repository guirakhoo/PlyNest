using System;
using System.Collections.Generic;
using System.Linq;
using System.Threading;
using System.Threading.Tasks;
using PlyNest.Core;
using Rhino;
using Rhino.Commands;
using Rhino.DocObjects;
using Rhino.Geometry;
using Rhino.Input;
using Rhino.Input.Custom;
using Rhino.UI;

namespace PlyNest
{
  /// <summary>Select panels or outlines, set the sheet, get nested sheets of cut curves.</summary>
  public sealed class PlyNestCommand : Command
  {
    public override string EnglishName => "PlyNest";

    static readonly string[] RotationNames = { "None", "By180", "By90", "Any" };

    protected override Result RunCommand(RhinoDoc doc, RunMode mode)
    {
      try { return Run(doc); }
      catch (Exception e)
      {
        RhinoApp.WriteLine("PlyNest: stopped. " + (e is AggregateException a ? a.GetBaseException() : e).Message);
        return Result.Failure;
      }
    }

    static Result Run(RhinoDoc doc)
    {
      var go = new GetObject();
      go.SetCommandPrompt("Select polysurfaces or closed curves to nest");
      go.GeometryFilter = ObjectType.Brep | ObjectType.Surface | ObjectType.PolysrfFilter | ObjectType.Extrusion |
                          ObjectType.Curve | ObjectType.Point | ObjectType.Annotation | ObjectType.Hatch;
      go.SubObjectSelect = false;
      go.GroupSelect = true;
      go.EnablePreSelect(true, true);
      go.GetMultiple(1, 0);
      if (go.CommandResult() != Result.Success) return go.CommandResult();
      var objects = go.Objects().Select(r => r.Object()).Where(o => o != null).GroupBy(o => o.Id).Select(g => g.First()).ToList();
      doc.Objects.UnselectAll();

      var s = new NestSettings();
      int copies = 1;
      var res = GetSettings(doc, s, ref copies);
      if (res != Result.Success) return res;

      double docTol = doc.ModelAbsoluteTolerance, angTol = doc.ModelAngleToleranceRadians;
      double chordTol = Math.Max(docTol, 1e-5 * Math.Max(s.SheetWidth, s.SheetHeight));
      var warnings = new List<string>();
      var parts = ReadParts(doc, objects, docTol, angTol, chordTol, copies, warnings);
      foreach (string w in warnings) RhinoApp.WriteLine("PlyNest: " + w);
      if (parts.Count == 0) { RhinoApp.WriteLine("PlyNest: nothing to nest."); return Result.Nothing; }

      // Different thicknesses come from different sheets.
      var groups = GroupByThickness(parts, Math.Max(2 * docTol, 0.004 * RhinoMath.UnitScale(UnitSystem.Inches, doc.ModelUnitSystem)));
      double totalTime = s.TimeLimitSeconds;
      int pieces = parts.Sum(p => p.Nest.Quantity);

      var solved = new List<(List<FlatPart> parts, NestResult result, NestSettings settings)>();
      foreach (var g in groups)
      {
        var gs = Copy(s);
        gs.TimeLimitSeconds = Math.Max(2, totalTime * g.Sum(p => p.Nest.Quantity) / pieces);
        var result = SolveWithProgress(doc, g.Select(p => p.Nest).ToList(), gs, Describe(doc, g[0].Thickness), out bool abandoned);
        if (abandoned) { RhinoApp.WriteLine("PlyNest: cancelled before a layout was found."); return Result.Cancel; }

        // Independent check before anything is drawn: spacing, edge margin, and every part present once.
        var errors = Validator.Check(g.Select(p => p.Nest).ToList(), gs, result);
        if (errors.Count > 0)
        {
          RhinoApp.WriteLine("PlyNest: the layout failed its final check, so nothing was added. " + string.Join("; ", errors.Take(5)));
          return Result.Failure;
        }
        solved.Add((g, result, gs));
      }

      // To the right of everything already in the file.
      var extent = doc.Objects.BoundingBox;
      var corner = extent.IsValid ? new Point3d(extent.Max.X + 0.15 * s.SheetWidth, extent.Min.Y, 0) : Point3d.Origin;
      var writer = new SheetWriter(doc, s);
      int sheets = 0;
      foreach (var (g, result, gs) in solved)
      {
        string thickness = Describe(doc, g[0].Thickness);
        writer.Write(g, result, corner, thickness.Length > 0 ? thickness + ", " : "");
        corner.Y += s.SheetHeight * 1.25;
        sheets += result.SheetCount;
        Report(g, result, thickness);
      }
      writer.LabelModel(parts);
      if (groups.Count > 1) RhinoApp.WriteLine($"PlyNest: {sheets} sheets in total across {groups.Count} thicknesses.");
      doc.Views.Redraw();
      return Result.Success;
    }

    // ---- settings -------------------------------------------------------------------------------

    static Result GetSettings(RhinoDoc doc, NestSettings s, ref int copies)
    {
      var units = doc.ModelUnitSystem;
      bool metric = units is UnitSystem.Millimeters or UnitSystem.Centimeters or UnitSystem.Meters;
      double k = metric ? RhinoMath.UnitScale(UnitSystem.Millimeters, units) : RhinoMath.UnitScale(UnitSystem.Inches, units);
      var store = PlyNestPlugIn.Instance?.Settings;
      string Key(string name) => name + "." + units; // remembered separately for each unit system
      double Load(string name, double fallback) => store?.GetDouble(Key(name), fallback) ?? fallback;

      double w = Load("Width", (metric ? 2440 : 96) * k), h = Load("Height", (metric ? 1220 : 48) * k);
      double spacing = Load("Spacing", (metric ? 6.5 : 0.25) * k), margin = Load("Margin", (metric ? 12 : 0.5) * k);
      int rotation = Math.Clamp(store?.GetInteger("Rotation", 2) ?? 2, 0, 3);
      bool inHoles = store?.GetBool("NestInHoles", true) ?? true;
      double time = store?.GetDouble("Seconds", 30) ?? 30;

      while (true)
      {
        var get = new GetOption();
        get.SetCommandPrompt("Sheet settings. Press Enter to nest");
        get.AcceptNothing(true);
        var oW = new OptionDouble(w, true, 0); var oH = new OptionDouble(h, true, 0);
        var oS = new OptionDouble(spacing, true, 0); var oM = new OptionDouble(margin, true, 0);
        var oI = new OptionToggle(inHoles, "No", "Yes");
        var oC = new OptionInteger(copies, 1, 10000);
        var oT = new OptionDouble(time, 1, 3600);
        get.AddOptionDouble("SheetWidth", ref oW, "Sheet width (grain direction)");
        get.AddOptionDouble("SheetHeight", ref oH, "Sheet height");
        get.AddOptionDouble("Spacing", ref oS, "Gap between parts (at least the cutter diameter)");
        get.AddOptionDouble("Margin", ref oM, "Gap to the sheet edge");
        int iR = get.AddOptionList("Rotation", RotationNames, rotation);
        get.AddOptionToggle("NestInHoles", ref oI);
        get.AddOptionInteger("Copies", ref oC, "Copies of every selected part");
        get.AddOptionDouble("Seconds", ref oT, "Search time in seconds");
        var r = get.Get();
        w = oW.CurrentValue; h = oH.CurrentValue; spacing = oS.CurrentValue; margin = oM.CurrentValue;
        inHoles = oI.CurrentValue; copies = oC.CurrentValue; time = oT.CurrentValue;
        if (r == GetResult.Option) { if (get.OptionIndex() == iR) rotation = get.Option().CurrentListOptionIndex; continue; }
        if (r != GetResult.Nothing) return Result.Cancel;
        if (w > 2 * margin && h > 2 * margin) break;
        RhinoApp.WriteLine("PlyNest: the margin leaves no usable sheet. Check SheetWidth, SheetHeight and Margin.");
      }

      s.SheetWidth = w; s.SheetHeight = h; s.Spacing = spacing; s.Margin = margin;
      s.Rotation = (RotationMode)rotation; s.NestInHoles = inHoles; s.TimeLimitSeconds = time;
      if (store != null)
      {
        store.SetDouble(Key("Width"), w); store.SetDouble(Key("Height"), h);
        store.SetDouble(Key("Spacing"), spacing); store.SetDouble(Key("Margin"), margin);
        store.SetInteger("Rotation", rotation); store.SetBool("NestInHoles", inHoles); store.SetDouble("Seconds", time);
        PlyNestPlugIn.Instance!.SaveSettings();
      }
      return Result.Success;
    }

    static NestSettings Copy(NestSettings s) => new()
    {
      SheetWidth = s.SheetWidth, SheetHeight = s.SheetHeight, Spacing = s.Spacing, Margin = s.Margin,
      Rotation = s.Rotation, NestInHoles = s.NestInHoles, TimeLimitSeconds = s.TimeLimitSeconds, Threads = s.Threads, Seed = s.Seed
    };

    // ---- input ----------------------------------------------------------------------------------

    static List<FlatPart> ReadParts(RhinoDoc doc, List<RhinoObject> objects, double docTol, double angTol, double chordTol, int copies, List<string> warnings)
    {
      var parts = new List<FlatPart>();
      var drawings = new List<RhinoObject>();
      double thick = 2 * RhinoMath.UnitScale(UnitSystem.Inches, doc.ModelUnitSystem);
      foreach (var o in objects)
      {
        if (o.Geometry is Curve || !TryBrep(o.Geometry, out Brep? brep)) { drawings.Add(o); continue; }
        string label = string.IsNullOrWhiteSpace(o.Attributes.Name) ? "" : o.Attributes.Name;
        string who = label.Length > 0 ? $"\"{label}\"" : $"object {o.Id.ToString()[..8]}";
        var part = PanelReader.Read(brep!, label, docTol, angTol, chordTol, out string? problem, out string? warning);
        if (part == null) { warnings.Add($"{who} skipped: it {problem}."); continue; }
        if (warning != null) warnings.Add($"{who} {warning}.");
        if (part.Thickness > thick) warnings.Add($"{who} is {part.Thickness:0.###} thick. Check that it is a single flat panel.");
        part.SourceId = o.Id;
        parts.Add(part);
      }
      parts.AddRange(CurveReader.Read(drawings, docTol, chordTol, warnings));

      int n = 0;
      foreach (var p in parts)
      {
        n++;
        if (string.IsNullOrWhiteSpace(p.Nest.Name)) p.Nest.Name = "P" + n;
        // A "Qty" attribute user text on the object multiplies its count.
        string? qty = doc.Objects.FindId(p.SourceId)?.Attributes.GetUserString("Qty");
        p.Nest.Quantity = copies * (int.TryParse(qty, out int q) && q > 0 ? q : 1);
      }
      return parts;
    }

    static bool TryBrep(GeometryBase g, out Brep? brep)
    {
      brep = g is Brep or Surface or Extrusion ? Brep.TryConvertBrep(g) : null;
      return brep != null;
    }

    static List<List<FlatPart>> GroupByThickness(List<FlatPart> parts, double tol)
    {
      var groups = new List<List<FlatPart>>();
      foreach (var p in parts.OrderByDescending(p => p.Thickness))
        if (groups.Count > 0 && groups[^1][0].Thickness - p.Thickness <= tol) groups[^1].Add(p);
        else groups.Add(new List<FlatPart> { p });
      return groups;
    }

    static string Describe(RhinoDoc doc, double thickness) =>
      thickness <= 2 * doc.ModelAbsoluteTolerance ? "" : $"{thickness:0.###} {doc.GetUnitSystemName(true, false, true, true)} thick";

    // ---- solve and report -----------------------------------------------------------------------

    static NestResult SolveWithProgress(RhinoDoc doc, List<NestPart> parts, NestSettings s, string label, out bool abandoned)
    {
      using var cts = new CancellationTokenSource();
      void OnEscape(object? sender, EventArgs e) => cts.Cancel();
      var latest = new NestProgress(0, 0, 0);
      object gate = new();
      RhinoApp.WriteLine($"PlyNest: nesting {parts.Sum(p => p.Quantity)} parts{(label.Length > 0 ? ", " + label : "")}. Press Esc to stop early and keep the best layout so far.");
      uint sn = doc.RuntimeSerialNumber;
      StatusBar.ShowProgressMeter(sn, 0, 100, "Nesting", true, true);
      RhinoApp.EscapeKeyPressed += OnEscape;
      try
      {
        var task = Task.Run(() => Solver.Solve(parts, s, cts.Token, p => { lock (gate) latest = p; }));
        while (!task.IsCompleted)
        {
          Thread.Sleep(30);
          NestProgress p; lock (gate) p = latest;
          StatusBar.UpdateProgressMeter(sn, p.Sheets > 0 ? $"Nesting: {p.Sheets} sheets" : "Nesting", (int)(100 * p.Fraction), true);
          RhinoApp.Wait();
        }
        var result = task.GetAwaiter().GetResult();
        abandoned = result.SheetCount == 0 && result.Unfit.Count < parts.Count;
        return result;
      }
      finally
      {
        RhinoApp.EscapeKeyPressed -= OnEscape;
        StatusBar.HideProgressMeter(sn);
      }
    }

    static void Report(List<FlatPart> parts, NestResult r, string thickness)
    {
      string head = "PlyNest: " + (thickness.Length > 0 ? thickness + ": " : "");
      if (r.Unfit.Count > 0)
        RhinoApp.WriteLine($"{head}{r.Unfit.Count} part(s) do not fit on a sheet and were left out: {string.Join(", ", r.Unfit.Take(10).Select(i => parts[i].Nest.Name))}{(r.Unfit.Count > 10 ? ", ..." : "")}");
      if (r.SheetCount == 0) return;
      string verdict = r.ProvenMinimum ? "No layout can use fewer with these settings." : $"At least {r.LowerBound} are needed; a longer search might still save {(r.SheetCount - r.LowerBound == 1 ? "one" : "some")}.";
      RhinoApp.WriteLine($"{head}{r.Placements.Count} parts on {r.SheetCount} sheet(s) ({string.Join(", ", r.Utilization.Select(u => u.ToString("P0")))} used). {verdict}");
    }
  }
}
