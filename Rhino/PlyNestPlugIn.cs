using System.Runtime.InteropServices;
using Rhino.PlugIns;

[assembly: Guid("91d28015-bc99-45b7-85d1-fc8399c7d6b8")]
[assembly: PlugInDescription(DescriptionType.Organization, "PlyNest")]

namespace PlyNest
{
  public sealed class PlyNestPlugIn : PlugIn
  {
    public PlyNestPlugIn() { Instance = this; }
    public static PlyNestPlugIn? Instance { get; private set; }
  }
}
