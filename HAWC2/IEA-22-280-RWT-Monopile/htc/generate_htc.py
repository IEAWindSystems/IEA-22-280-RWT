"""Generate HTC cases from DLC workbooks using only the Python standard library.

Run ``python generate_htc.py`` from any directory. Existing files are protected;
pass ``--overwrite`` to replace them. Excel formulas are not recalculated: save
the workbooks in Excel first to update their cached results.

The first sheet's first row contains the tags. Each following row produces a
file named after [Case id.] in a folder named after the workbook. If there are
multiple master templates, their stems are appended to the case filenames.
"""

import argparse
import posixpath
import re
import xml.etree.ElementTree as ET
import zipfile
from pathlib import Path


ROOT = Path(__file__).resolve().parent
MAIN = "{http://schemas.openxmlformats.org/spreadsheetml/2006/main}"
DOC_REL = "{http://schemas.openxmlformats.org/officeDocument/2006/relationships}"
PKG_REL = "{http://schemas.openxmlformats.org/package/2006/relationships}"
CELL_COLUMN = re.compile(r"^([A-Z]+)[0-9]+$")
INVALID_FILENAME = re.compile(r'[<>:"/\\|?*\x00-\x1f]')
RESERVED_FILENAME = re.compile(r"^(CON|PRN|AUX|NUL|COM[1-9]|LPT[1-9])(?:\.|$)", re.I)


def read_workbook(path):
    """Return tag/value mappings from the first sheet, using cached values."""
    with zipfile.ZipFile(path) as archive:
        workbook = ET.fromstring(archive.read("xl/workbook.xml"))
        sheet = workbook.find(f"{MAIN}sheets/{MAIN}sheet")
        if sheet is None:
            raise ValueError(f"{path.name}: workbook has no worksheets")
        relationships = ET.fromstring(archive.read("xl/_rels/workbook.xml.rels"))
        relationship_id = sheet.get(f"{DOC_REL}id")
        relationship = next(
            (rel for rel in relationships.findall(f"{PKG_REL}Relationship")
             if rel.get("Id") == relationship_id),
            None,
        )
        if relationship is None or relationship.get("TargetMode") == "External":
            raise ValueError(f"{path.name}: first worksheet relationship is invalid")
        target = relationship.get("Target")
        if not target:
            raise ValueError(f"{path.name}: first worksheet target is missing")
        sheet_path = posixpath.normpath(
            target.lstrip("/") if target.startswith("/") else posixpath.join("xl", target)
        )

        strings = []
        if "xl/sharedStrings.xml" in archive.namelist():
            shared = ET.fromstring(archive.read("xl/sharedStrings.xml"))
            strings = [
                "".join(node.text or "" for node in item.iter(f"{MAIN}t"))
                for item in shared.findall(f"{MAIN}si")
            ]
        worksheet = ET.fromstring(archive.read(sheet_path))

    def row_values(row):
        values = {}
        for cell in row.findall(f"{MAIN}c"):
            reference = cell.get("r", "")
            match = CELL_COLUMN.fullmatch(reference)
            if not match:
                raise ValueError(f"{path.name}: invalid cell reference {reference!r}")
            kind = cell.get("t")
            value = cell.find(f"{MAIN}v")
            formula = cell.find(f"{MAIN}f")
            if kind == "e":
                raise ValueError(f"{path.name}: Excel error in {reference}: {value.text if value is not None else ''}")
            if formula is not None and (value is None or value.text is None):
                raise ValueError(f"{path.name}: formula in {reference} has no cached value; recalculate and save the workbook")
            if kind == "inlineStr":
                text = "".join(node.text or "" for node in cell.iter(f"{MAIN}t"))
            else:
                text = value.text if value is not None and value.text is not None else ""
                if kind == "s":
                    try:
                        index = int(text)
                        if index < 0:
                            raise ValueError("negative shared string index")
                        text = strings[index]
                    except (ValueError, IndexError) as exc:
                        raise ValueError(f"{path.name}: invalid shared string in {reference}") from exc
                elif kind == "b":
                    if text not in ("0", "1"):
                        raise ValueError(f"{path.name}: invalid boolean in {reference}")
                    text = "TRUE" if text == "1" else "FALSE"
            values[match.group(1)] = text
        return values

    rows = worksheet.findall(f"{MAIN}sheetData/{MAIN}row")
    if not rows:
        raise ValueError(f"{path.name}: first worksheet is empty")
    headers = {column: value for column, value in row_values(rows[0]).items() if value}
    if "[Case id.]" not in headers.values():
        raise ValueError(f"{path.name}: first row must contain [Case id.]")
    if len(set(headers.values())) != len(headers):
        raise ValueError(f"{path.name}: duplicate headers")
    cases = []
    for row in rows[1:]:
        values = row_values(row)
        if not any(values.values()):
            continue
        cases.append((row.get("r", "?"), {tag: values.get(column, "") for column, tag in headers.items()}))
    if not cases:
        raise ValueError(f"{path.name}: first worksheet contains no cases")
    return cases


def validate_case_id(case_id, workbook, row):
    if (not case_id or case_id in (".", "..") or case_id[-1] in " ."
            or INVALID_FILENAME.search(case_id) or RESERVED_FILENAME.match(case_id)):
        raise ValueError(f"{workbook.name}: row {row} has an invalid [Case id.]: {case_id!r}")


def generate(root, overwrite=False):
    workbooks = sorted((root / "DLC").glob("*.xlsx"))
    masters = sorted((root / "_master").glob("*.htc"))
    if not workbooks:
        raise ValueError(f"No .xlsx files found in {root / 'DLC'}")
    if not masters:
        raise ValueError(f"No .htc files found in {root / '_master'}")

    templates = []
    for master in masters:
        with master.open("r", encoding="utf-8", newline="") as stream:
            templates.append((master, stream.read()))

    jobs = []
    destinations = set()
    for workbook in workbooks:
        for row, values in read_workbook(workbook):
            case_id = values["[Case id.]"]
            validate_case_id(case_id, workbook, row)
            for master, template in templates:
                suffix = f"_{master.stem}" if len(templates) > 1 else ""
                destination = root / workbook.stem / f"{case_id}{suffix}.htc"
                key = str(destination).casefold()
                if key in destinations:
                    raise ValueError(f"Duplicate output filename: {destination}")
                destinations.add(key)
                if destination.exists() and not overwrite:
                    raise FileExistsError(f"Output already exists: {destination} (use --overwrite to replace)")
                jobs.append((destination, template, values))

    for destination, template, values in jobs:
        pattern = re.compile("|".join(re.escape(tag) for tag in values))
        content = pattern.sub(lambda match: values[match.group()], template)
        destination.parent.mkdir(parents=True, exist_ok=True)
        with destination.open("w" if overwrite else "x", encoding="utf-8", newline="") as stream:
            stream.write(content)
    return len(jobs)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--overwrite", action="store_true", help="replace existing output files")
    args = parser.parse_args()
    try:
        count = generate(ROOT, overwrite=args.overwrite)
    except (OSError, ValueError, KeyError, ET.ParseError, zipfile.BadZipFile) as exc:
        parser.exit(1, f"Error: {exc}\n")
    print(f"Generated {count} HTC files.")


if __name__ == "__main__":
    main()
