"""Simple helpers to read and write CSV/XLSX files, plus shared input validation."""

from __future__ import annotations

import csv
from pathlib import Path
from typing import Any, Callable, Iterable


def _as_path(path: str | Path) -> Path:
    return path if isinstance(path, Path) else Path(path)


def read_csv(path: str | Path, encoding: str = "utf-8") -> list[dict[str, Any]]:
    """Read a CSV file and return a list of row dictionaries."""
    file_path = _as_path(path)
    with file_path.open("r", newline="", encoding=encoding) as csvfile:
        return list(csv.DictReader(csvfile))


def write_csv(
    path: str | Path,
    rows: Iterable[dict[str, Any]],
    fieldnames: list[str] | None = None,
    encoding: str = "utf-8",
) -> Path:
    """Write rows to CSV and return the output path."""
    file_path = _as_path(path)
    file_path.parent.mkdir(parents=True, exist_ok=True)

    row_list = list(rows)
    if not row_list:
        raise ValueError("rows cannot be empty")

    if fieldnames is None:
        fieldnames = list(row_list[0].keys())

    with file_path.open("w", newline="", encoding=encoding) as csvfile:
        writer = csv.DictWriter(csvfile, fieldnames=fieldnames)
        writer.writeheader()
        writer.writerows(row_list)

    return file_path


def read_xlsx(path: str | Path, sheet_name: str | None = None) -> list[dict[str, Any]]:
    """Read an XLSX sheet and return a list of row dictionaries."""
    try:
        from openpyxl import load_workbook
    except ImportError as exc:
        raise ImportError("openpyxl is required for XLSX support") from exc

    file_path = _as_path(path)
    workbook = load_workbook(filename=file_path, data_only=True, read_only=True)

    if sheet_name is None:
        sheet = workbook.active
    else:
        if sheet_name not in workbook.sheetnames:
            workbook.close()
            raise ValueError(f"Sheet '{sheet_name}' not found in '{file_path}'.")
        sheet = workbook[sheet_name]

    rows = list(sheet.iter_rows(values_only=True))
    workbook.close()

    if not rows:
        return []

    headers = [str(cell) if cell is not None else "" for cell in rows[0]]
    data_rows = rows[1:]
    return [dict(zip(headers, row)) for row in data_rows]


def write_xlsx(
    path: str | Path,
    rows: Iterable[dict[str, Any]],
    sheet_name: str = "Sheet1",
) -> Path:
    """Write rows to XLSX and return the output path."""
    try:
        from openpyxl import Workbook
    except ImportError as exc:
        raise ImportError("openpyxl is required for XLSX support") from exc

    file_path = _as_path(path)
    file_path.parent.mkdir(parents=True, exist_ok=True)

    row_list = list(rows)
    if not row_list:
        raise ValueError("rows cannot be empty")

    headers = list(row_list[0].keys())

    workbook = Workbook()
    sheet = workbook.active
    sheet.title = sheet_name

    sheet.append(headers)
    for row in row_list:
        sheet.append([row.get(col) for col in headers])

    workbook.save(file_path)
    workbook.close()
    return file_path


# ---------------------------------------------------------------------------
# Shared input validation
#
# These helpers centralize the numeric/type/list validation that was
# previously scattered and duplicated across geometrylib, curvelib, printlib,
# srflib, and kukalib. Other libs modules delegate to these internally while
# keeping their own public signatures unchanged.
# ---------------------------------------------------------------------------


class ValidationError(ValueError):
    """Raised when a validated value fails a domain/type/range check.

    Subclasses ValueError so existing ``except ValueError`` call sites
    continue to work unchanged.
    """


def report_issue(message: str, level: str = "warning", component: Any = None) -> None:
    """Report a message via a Grasshopper component if available, else print it.

    Mirrors the graceful-degradation pattern already used by
    ``scripts/kuka.py``'s ``_warn()``: when a live GH ``component`` (typically
    ``ghenv.Component``) is supplied, emit a runtime message; otherwise (e.g.
    when called from plain Python or a headless test) fall back to ``print``.
    """
    if component is not None:
        try:
            from Grasshopper.Kernel import GH_RuntimeMessageLevel as _RML

            level_map = {
                "remark": _RML.Remark,
                "warning": _RML.Warning,
                "error": _RML.Error,
            }
            component.AddRuntimeMessage(level_map.get(level, _RML.Warning), message)
            return
        except Exception:
            pass
    print(message)


def is_number(value: Any) -> bool:
    """Return True when value is an int or float, excluding bool."""
    return isinstance(value, (int, float)) and not isinstance(value, bool)


def as_list(value: Any) -> list:
    """Normalise a Grasshopper input to a Python list.

    None -> []; a list or tuple -> a list copy; any other non-string iterable
    (for example the .NET List a list-access input can deliver) -> a list of
    its items; anything else (one item from an item-access input) -> [value].
    Objects that are themselves iterable, such as a Rhino Polyline, are
    expanded: wrap them in a list first if they are meant as one item.
    """
    if value is None:
        return []
    if isinstance(value, (list, tuple)):
        return list(value)
    if isinstance(value, (str, bytes)):
        return [value]
    try:
        return list(value)
    except TypeError:
        return [value]


def optional_input(scope: dict, name: str, default: Any = None) -> Any:
    """Value of an optional Grasshopper input, default when it is missing or not connected.

    scope: the script's globals(), where Grasshopper puts the inputs. An input
    that does not exist on the component, or is None or empty text, gives default.
    """
    value = scope.get(name)
    return default if value is None or (isinstance(value, str) and value == "") else value


def to_float(name: str, value: Any) -> float:
    """Number or numeric text -> float, else raise ValidationError.

    A GH Panel connected to an input without a type hint delivers text
    ("40"), so component scripts convert their inputs with this before
    passing them to library functions, which expect real numbers.
    """
    if is_number(value):
        return float(value)
    if isinstance(value, str):
        try:
            return float(value.strip())
        except ValueError:
            pass
    raise ValidationError("{} must be numeric (got {!r}).".format(name, value))


_TRUE_TEXT = ("true", "1", "yes", "y", "on")
_FALSE_TEXT = ("false", "0", "no", "n", "off")


def to_bool(name: str, value: Any) -> bool:
    """bool, 0/1 or true/false text -> bool, else raise ValidationError.

    bool("False") is True, so text from a GH Panel must not go through bool().
    """
    if isinstance(value, bool):
        return value
    if is_number(value) and value in (0, 1):
        return bool(value)
    if isinstance(value, str):
        text = value.strip().lower()
        if text in _TRUE_TEXT:
            return True
        if text in _FALSE_TEXT:
            return False
    raise ValidationError("{} must be true or false (got {!r}).".format(name, value))


def to_colour(name: str, value: Any) -> tuple:
    """Colour in any common GH or numeric format -> (A, R, G, B) ints 0..255.

    Accepted:
      - a GH / System.Drawing colour (anything with R, G, B and optionally A);
      - 3 (R, G, B) or 4 (A, R, G, B) numbers as a list or tuple: ints 0..255,
        or floats 0..1 when every number is a float of at most 1;
      - text "r,g,b" / "a,r,g,b" (same rules; numbers with a '.' are floats),
        "#rrggbb" / "#aarrggbb", or a colour name ("red"), looked up through
        System.Drawing when it is available (inside Rhino);
      - a packed integer: 0..0xFFFFFF is RGB (alpha 255), anything else is
        ARGB as System.Drawing.Color.ToArgb() gives it (may be negative).
    Anything else raises ValidationError.
    """
    if value is None or isinstance(value, bool):
        raise ValidationError("{} must be a colour (got {!r}).".format(name, value))
    if all(hasattr(value, ch) for ch in ("R", "G", "B")):
        return (int(getattr(value, "A", 255)), int(value.R), int(value.G), int(value.B))
    if isinstance(value, int):
        packed = value & 0xFFFFFFFF
        if 0 <= value <= 0xFFFFFF:
            packed |= 0xFF000000
        return tuple((packed >> shift) & 0xFF for shift in (24, 16, 8, 0))
    if isinstance(value, str):
        text = value.strip()
        if text.startswith("#"):
            digits = text[1:]
            try:
                raw = [int(digits[i:i + 2], 16) for i in range(0, len(digits), 2)]
            except ValueError:
                raw = []
            if len(digits) in (6, 8) and raw:
                return tuple(raw) if len(raw) == 4 else (255,) + tuple(raw)
            raise ValidationError("{}: {!r} is not #rrggbb or #aarrggbb.".format(name, value))
        if "," in text:
            try:
                value = [float(part) if "." in part else int(part) for part in text.split(",")]
            except ValueError:
                raise ValidationError("{}: {!r} is not a list of numbers.".format(name, text)) from None
        else:
            try:
                from System.Drawing import Color  # only inside Rhino
                named = Color.FromName(text)
                if named.IsKnownColor:
                    return (int(named.A), int(named.R), int(named.G), int(named.B))
            except ImportError:
                pass
            raise ValidationError("{}: unknown colour {!r}.".format(name, value))
    try:
        nums = list(value)
    except TypeError:
        raise ValidationError("{} must be a colour (got {!r}).".format(name, value)) from None
    if len(nums) not in (3, 4) or not all(is_number(n) for n in nums):
        raise ValidationError("{} needs 3 (RGB) or 4 (ARGB) numbers (got {!r}).".format(name, value))
    if all(isinstance(n, float) and n <= 1.0 for n in nums):
        nums = [n * 255.0 for n in nums]
    nums = [int(round(n)) for n in nums]
    if any(n < 0 or n > 255 for n in nums):
        raise ValidationError("{} values must be 0..255 (or 0..1 floats) (got {!r}).".format(name, value))
    if len(nums) == 3:
        nums = [255] + nums
    return tuple(nums)


def match_count(name: str, values: Any, count: int) -> list:
    """Per-item input -> a list of exactly count values.

    One value is repeated count times; count values are returned as a list;
    an empty input gives []; any other length raises ValidationError naming
    the input. Use it for GH inputs that take "one value or one per point".
    """
    items = as_list(values)
    if not items:
        return []
    if len(items) == 1:
        return items * count
    if len(items) == count:
        return items
    raise ValidationError("{} has {} values: give 1 or one per point ({}).".format(
        name, len(items), count))


def require_list(name: str, value: Any) -> list | tuple:
    """Ensure value is a list/tuple and return it, else raise ValidationError."""
    if value is None or not isinstance(value, (list, tuple)):
        raise ValidationError("{} should be a list or tuple.".format(name))
    return value


def require_nonempty_list(name: str, value: Any) -> list | tuple:
    """Ensure value is a non-empty list/tuple and return it."""
    value = require_list(name, value)
    if len(value) == 0:
        raise ValidationError("{} should not be empty.".format(name))
    return value


def validate_scalar(
    name: str,
    value: Any,
    min_value: float | None = None,
    max_value: float | None = None,
    allow_zero: bool = True,
) -> float:
    """Validate a numeric scalar and optionally enforce lower/upper bounds.

    Returns the value coerced to float. ``allow_zero`` controls whether
    ``min_value`` itself is an accepted value (``>=``) or excluded (``>``).
    """
    if not is_number(value):
        raise ValidationError("{} must be numeric.".format(name))
    value = float(value)
    if min_value is not None:
        if allow_zero:
            if value < min_value:
                raise ValidationError("{} must be >= {}.".format(name, min_value))
        elif value <= min_value:
            raise ValidationError("{} must be > {}.".format(name, min_value))
    if max_value is not None and value > max_value:
        raise ValidationError("{} must be <= {}.".format(name, max_value))
    return value


def validate_type(
    name: str,
    value: Any,
    expected_type: type,
    component: Any = None,
    allow_none: bool = False,
    coercer: Callable[[Any], Any] | None = None,
) -> Any:
    """Validate a value's type (with optional coercion), reporting via report_issue.

    Raises ValidationError when a required value is missing, TypeError when
    it has the wrong type or fails coercion — matching the exception types
    previously raised by ``geometrylib.validate_input``.
    """
    if value is None:
        if allow_none:
            return None
        report_issue("{} is missing.".format(name), level="warning", component=component)
        raise ValidationError("{} is missing".format(name))

    if coercer is not None:
        try:
            value = coercer(value)
        except Exception:
            report_issue(
                "{} could not be coerced to {}.".format(name, expected_type),
                level="warning",
                component=component,
            )
            raise

    if not isinstance(value, expected_type):
        report_issue(
            "{} must be {}. Got {}.".format(name, expected_type, type(value).__name__),
            level="warning",
            component=component,
        )
        raise TypeError("{} has wrong type".format(name))

    return value
