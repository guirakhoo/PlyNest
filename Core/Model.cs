using System;
using System.Collections.Generic;
using Clipper2Lib;

namespace PlyNest.Core
{
  /// <summary>Which rotations the solver may apply to a part.</summary>
  public enum RotationMode
  {
    /// <summary>As supplied. Grain direction and sense are both kept.</summary>
    Fixed,
    /// <summary>0 and 180 degrees. Grain axis is kept.</summary>
    HalfTurn,
    /// <summary>0, 90, 180 and 270 degrees.</summary>
    QuarterTurn,
    /// <summary>Edge-aligned angles plus 15 degree steps.</summary>
    Free
  }

  /// <summary>A flat part, in model units.</summary>
  public sealed class NestPart
  {
    public string Name = "";
    public PathD Outer = new();
    public List<PathD> Holes = new();
    /// <summary>Largest distance between the polygon and the true curve. Zero for polylines.</summary>
    public double CurveTolerance;
    public int Quantity = 1;
  }

  public sealed class NestSettings
  {
    public double SheetWidth = 96;
    public double SheetHeight = 48;
    /// <summary>Minimum clear distance between parts. Must be at least the cutter diameter or kerf.</summary>
    public double Spacing = 0.25;
    /// <summary>Minimum clear distance from a part to the sheet edge.</summary>
    public double Margin = 0.5;
    public RotationMode Rotation = RotationMode.QuarterTurn;
    /// <summary>Allow parts to be placed inside the through-holes of other parts.</summary>
    public bool NestInHoles = true;
    public double TimeLimitSeconds = 30;
    public int Threads = Math.Max(1, Environment.ProcessorCount - 1);
    public int Seed = 1;
  }

  /// <summary>
  /// Maps a source point p to sheet coordinates (origin at the sheet's lower left corner):
  /// rotate (p - Ref) by AngleDegrees about the origin, then add (X, Y).
  /// </summary>
  public sealed class Placement
  {
    public int Part;
    public int Copy;
    public int Sheet;
    public double AngleDegrees;
    public double RefX, RefY;
    public double X, Y;

    public PointD Map(PointD p)
    {
      Geo.SinCos(AngleDegrees, out double s, out double c);
      double dx = p.x - RefX, dy = p.y - RefY;
      return new PointD(c * dx - s * dy + X, s * dx + c * dy + Y);
    }
  }

  public sealed class NestResult
  {
    public List<Placement> Placements = new();
    /// <summary>Parts that do not fit on an empty sheet in any allowed rotation.</summary>
    public List<int> Unfit = new();
    public int SheetCount;
    /// <summary>No layout can use fewer sheets than this under the same settings.</summary>
    public int LowerBound;
    public bool ProvenMinimum => SheetCount > 0 && SheetCount <= LowerBound;
    /// <summary>Part area over full sheet area, per sheet.</summary>
    public double[] Utilization = Array.Empty<double>();
    public bool Cancelled;
    public double Seconds;
    public long Iterations;
  }

  public readonly struct NestProgress
  {
    public readonly double Fraction;
    public readonly int Sheets;
    public readonly int LowerBound;
    public NestProgress(double fraction, int sheets, int lowerBound)
    { Fraction = fraction; Sheets = sheets; LowerBound = lowerBound; }
  }
}
