"""Run inside Revit's Python environment or RevitPythonShell to export wall JSON.

This is a Revit-side exporter, not a native RVT parser. It writes geometry and
constraints consumed by scripts/bim_takeoff.py after the JSON is uploaded.
"""
import json
from Autodesk.Revit.DB import BuiltInCategory, BuiltInParameter, FilteredElementCollector, Wall
from System.Windows.Forms import DialogResult, SaveFileDialog

doc = __revit__.ActiveUIDocument.Document
meters_per_foot = 0.3048


def parameter_value(element, bip, fallback=0.0):
    parameter = element.get_Parameter(bip)
    if parameter and parameter.HasValue:
        try:
            return parameter.AsDouble()
        except Exception:
            return fallback
    return fallback


def named_parameter(element, name):
    parameter = element.LookupParameter(name)
    if parameter and parameter.HasValue:
        try:
            return parameter.AsDouble()
        except Exception:
            return None
    return None


walls = []
levels = {level.Id: level for level in FilteredElementCollector(doc).OfCategory(BuiltInCategory.OST_Levels).WhereElementIsNotElementType()}
for wall in FilteredElementCollector(doc).OfClass(Wall).WhereElementIsNotElementType():
    location = wall.Location
    if not location or not hasattr(location, "Curve"):
        continue
    curve = location.Curve
    base_id = wall.get_Parameter(BuiltInParameter.WALL_BASE_CONSTRAINT).AsElementId()
    top_id = wall.get_Parameter(BuiltInParameter.WALL_HEIGHT_TYPE).AsElementId()
    base_level = levels.get(base_id)
    top_level = levels.get(top_id)
    base_offset = parameter_value(wall, BuiltInParameter.WALL_BASE_OFFSET)
    top_offset = parameter_value(wall, BuiltInParameter.WALL_TOP_OFFSET)
    base_elevation = (base_level.Elevation if base_level else 0.0) + base_offset
    unconnected_height = parameter_value(wall, BuiltInParameter.WALL_USER_HEIGHT_PARAM)
    top_elevation = (top_level.Elevation + top_offset) if top_level else (base_elevation + unconnected_height)
    height = max(0.0, top_elevation - base_elevation)
    opening_area = 0.0
    try:
        for insert_id in wall.FindInserts(True, False, False, False):
            insert = doc.GetElement(insert_id)
            width = named_parameter(insert, "Width") or named_parameter(insert, "Rough Width") or 0.0
            opening_height = named_parameter(insert, "Height") or named_parameter(insert, "Rough Height") or 0.0
            opening_area += width * opening_height * meters_per_foot * meters_per_foot
    except Exception:
        pass
    start = curve.GetEndPoint(0); end = curve.GetEndPoint(1)
    walls.append({
        "id": str(wall.Id.IntegerValue),
        "wallRef": wall.LookupParameter("Mark").AsString() if wall.LookupParameter("Mark") else str(wall.Id.IntegerValue),
        "levelName": base_level.Name if base_level else "Unassigned level",
        "zone": "Revit model",
        "length": curve.Length * meters_per_foot,
        "height": height * meters_per_foot,
        "thickness": wall.Width * meters_per_foot,
        "baseLevel": base_elevation * meters_per_foot,
        "topLevel": top_elevation * meters_per_foot,
        "openingsArea": opening_area,
        "measurementBasis": "Centre-to-centre",
        "centerlinePoints": [[start.X * meters_per_foot, start.Y * meters_per_foot], [end.X * meters_per_foot, end.Y * meters_per_foot]],
        "confidence": "HIGH"
    })

dialog = SaveFileDialog()
dialog.Filter = "BIM wall JSON (*.json)|*.json"
dialog.FileName = "revit-walls.json"
if dialog.ShowDialog() == DialogResult.OK:
    with open(dialog.FileName, "w") as output:
        json.dump({"units": "m", "walls": walls}, output, indent=2)
    print("Exported {0} walls to {1}".format(len(walls), dialog.FileName))
