"""Load a model from any folder name.

On Windows, MuJoCo cannot open a path with characters outside ASCII, such as "Đồ án".
Python can. For those paths, read the model and every file it names here and give MuJoCo
the contents. Nothing is copied or written. All other paths use MuJoCo's own loader.
"""

from __future__ import annotations

import os
import xml.etree.ElementTree as ET
from pathlib import Path, PurePosixPath
from typing import TYPE_CHECKING

if TYPE_CHECKING:
    import mujoco as mj


def load_model(path: Path) -> mj.MjModel:
    import mujoco as mj

    if _mujoco_can_open(path):
        return mj.MjModel.from_xml_path(str(path))
    return load_spec(path).compile()


def load_spec(path: Path) -> mj.MjSpec:
    """An editable model. Compile it after making changes."""
    import mujoco as mj

    if _mujoco_can_open(path):
        return mj.MjSpec.from_file(str(path))
    documents, assets = _find_files(path)
    for name in documents:
        if not PurePosixPath(name).name.isascii():
            raise ValueError(
                f"MuJoCo cannot include {name}. Rename that file with plain letters. "
                "Its folder can keep any name."
            )
    contents = {name: file.read_bytes() for name, file in assets.items()}
    # MuJoCo looks for the path written in the model, then for the name alone in lower case.
    # The second form covers assets of an included model. Skip a name that two files share.
    names = [_lower(name) for name in contents]
    for name, data in list(contents.items()):
        if names.count(_lower(name)) == 1:
            contents.setdefault(_lower(name), data)
    return mj.MjSpec.from_string(
        path.read_text(encoding="utf-8"),
        include={name: file.read_bytes() for name, file in documents.items()},
        assets=contents,
    )


def _mujoco_can_open(path: Path) -> bool:
    if os.name != "nt":
        return True
    documents, assets = _find_files(path)
    return all(name.isascii() for name in (str(path), *documents, *assets))


def _lower(name: str) -> str:
    return PurePosixPath(name).name.encode().lower().decode()  # ASCII letters only


def _find_files(main: Path) -> tuple[dict[str, Path], dict[str, Path]]:
    """Included models and assets by the path MuJoCo uses. MuJoCo reports missing ones."""
    documents = {"": main}
    queue = [""]
    wanted: list[tuple[str, str]] = []
    folders: dict[str, list[str]] = {"meshdir": [], "texturedir": [], "assetdir": []}

    def find(name: str, places: list[str]) -> tuple[str, Path] | None:
        name = name.replace("\\", "/")
        # Also try the name alone, for strippath models and package:// links.
        for part in (name, PurePosixPath(name).name):
            for place in places:
                key = str(PurePosixPath(place) / part)
                if (main.parent / key).is_file():
                    return key, main.parent / key
        return None

    for document in queue:  # Grows as included models are found.
        beside = str(PurePosixPath(document).parent)
        try:
            root = ET.parse(documents[document]).getroot()
        except ET.ParseError:
            continue  # MuJoCo explains the mistake better.
        for element in root.iter():
            for key, value in element.attrib.items():
                if element.tag == "compiler" and key in folders:
                    folders[key] += [value, str(PurePosixPath(beside) / value)]
                elif not key.startswith("file"):
                    continue
                elif element.tag in ("include", "model"):
                    found = find(value, [".", beside])
                    if found is not None and found[0] not in documents:
                        documents[found[0]] = found[1]
                        queue.append(found[0])
                else:
                    kind = "texturedir" if element.tag == "texture" else "meshdir"
                    wanted.append((kind, value))
    del documents[""]
    beside_all = [str(PurePosixPath(document).parent) for document in documents]
    assets: dict[str, Path] = {}
    for kind, name in wanted:
        found = find(name, [*folders[kind], *folders["assetdir"], ".", *beside_all])
        if found is not None:
            assets[found[0]] = found[1]
    return documents, assets
