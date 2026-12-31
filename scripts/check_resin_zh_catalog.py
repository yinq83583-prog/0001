"""Check the actual installed Windows x64 Simplified Chinese MO catalog."""
import argparse
import gettext
from pathlib import Path

EXPECTED = {
    "Automatic supports": "自动支撑",
    "Minimum point spacing": "最小支撑点间距",
    "Support tip diameter": "支撑尖端直径",
    "Support head": "支撑接触头",
    "Automatic generation": "自动生成",
    "Pad": "底筏",
    "Hollowing": "掏空",
    "Exposure": "曝光",
    "Size and coordinates": "尺寸与坐标",
    "Corrections": "尺寸补偿",
    "Detached contacts": "脱离接触点",
    "Deep contacts": "过深接触点",
    "Overlapping pairs": "重叠对数",
    "Suspected penetrating vertices": "疑似穿透顶点",
    "Slicing mode": "切片模式",
    "Select one model in the 3D view first.": "请先在三维视图中选择一个模型。",
    "Edit support points": "编辑支撑点",
    "Generate supports before editing support points.": "请先生成支撑，再编辑支撑点。",
    "Select support points to edit (model coordinates).": "选择要编辑的支撑点（模型坐标）。",
    "Delete selected support points": "删除选中的支撑点",
    "Change selected support tip diameters": "修改选中支撑的尖端直径",
    "Support tip diameter in mm (0.05 - 5.0)": "支撑尖端直径（毫米，0.05 - 5.0）",
    "Enter a valid diameter between 0.05 and 5.0 mm.": "请输入 0.05 至 5.0 毫米之间的有效直径。",
    "Keep at least one support point, or disable supports in the process settings.": "请保留至少一个支撑点，或在工艺设置中禁用支撑。",
    "Support points changed. Select them again.": "支撑点已变化，请重新选择。",
    "STL file (*.stl)": "STL 文件 (*.stl)",
    "Review limited": "检查受限",
    "Automatic crossbrace": "自动斜撑",
    "Portrait": "纵向",
    "Landscape": "横向",
    "Supports": "支撑",
    "Estimated print time": "预计打印时间",
    "Application is closing": "应用程序正在关闭",
    "Closing Application. Current project is modified.": "正在关闭应用程序。当前工程已修改。"
}

def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("catalog", type=Path)
    args = parser.parse_args()
    with args.catalog.open("rb") as stream:
        catalog = gettext.GNUTranslations(stream)
    missing = [(key, expected, catalog.gettext(key)) for key, expected in EXPECTED.items()
               if catalog.gettext(key) != expected]
    if missing:
        for key, expected, actual in missing:
            # ASCII escapes retain evidence under Windows CI console encodings.
            print(f"Missing or mismatched Simplified Chinese: {key!r}; expected={ascii(expected)} actual={ascii(actual)}")
        raise SystemExit(1)
    print(f"Installed Simplified Chinese resin UI catalog: PASS ({len(EXPECTED)} exact translations)")

if __name__ == "__main__":
    main()
