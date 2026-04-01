#
#  Copyright 2026 Proximity Robotics & Automation GmbH
#
#  Licensed under the Apache License, Version 2.0 (the “License”);
#  you may not use this file except in compliance with the License.
#  You may obtain a copy of the License at
#
#        http://www.apache.org/licenses/LICENSE-2.0
#
#  Unless required by applicable law or agreed to in writing, software
#  distributed under the License is distributed on an “AS IS” BASIS,
#  WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
#  See the License for the specific language governing permissions and
#  limitations under the License.
#


"""File-path validation helpers for robot descriptions and USD assets."""

from pathlib import Path

ROBOT_DESCRIPTION_EXTS = [".urdf", ".xacro", ".urdf.xacro"]
USD_EXTS = [".usd", ".usda", ".usdc", ".usdz"]


def is_filepath_valid(
    filepath: str | Path | None,
    valid_extensions: list[str],
    check_existence: bool = False,
    allow_none: bool = False,
) -> bool | tuple[bool, bool]:
    """Check whether a file path has one of the allowed extensions.

    :param filepath: Path to validate. ``None`` is handled according to
        *allow_none*.
    :type filepath: str | pathlib.Path | None
    :param valid_extensions: Allowed full extensions (e.g. ``[".urdf", ".urdf.xacro"]``).
    :type valid_extensions: list[str]
    :param check_existence: When ``True``, also checks whether the file exists
        and returns a ``(is_valid, exists)`` tuple instead of a single bool.
    :type check_existence: bool
    :param allow_none: Whether ``None`` counts as a valid path.
    :type allow_none: bool
    :returns: ``bool`` when *check_existence* is ``False``,
        ``(is_valid, exists)`` tuple when ``True``.
    :rtype: bool | tuple[bool, bool]
    """
    if filepath is None:
        if check_existence:
            return allow_none, False
        return allow_none

    filepath = Path(filepath)
    ext_valid = any("".join(filepath.suffixes) == ext for ext in valid_extensions)

    if check_existence:
        exists = filepath.is_file()
        return ext_valid, exists

    return ext_valid


def is_robot_description_filepath_valid(
    filepath: str | Path | None, check_existence: bool = True, allow_none: bool = False
) -> bool:
    """Validate a robot-description file path against :data:`ROBOT_DESCRIPTION_EXTS`.

    :param filepath: Path to a ``.urdf``, ``.xacro`` or ``.urdf.xacro`` file.
    :type filepath: str | pathlib.Path | None
    :param check_existence: Also verify the file exists on disk.
    :type check_existence: bool
    :param allow_none: Treat ``None`` as valid.
    :type allow_none: bool
    :returns: See :func:`is_filepath_valid`.
    :rtype: bool | tuple[bool, bool]
    """
    return is_filepath_valid(
        filepath=filepath,
        valid_extensions=ROBOT_DESCRIPTION_EXTS,
        check_existence=check_existence,
        allow_none=allow_none,
    )


def is_usd_filepath_valid(
    filepath: str | None, check_existence: bool = False, allow_none: bool = False
) -> bool:
    """Validate a USD file path against :data:`USD_EXTS`.

    :param filepath: Path to a ``.usd``, ``.usda``, ``.usdc`` or ``.usdz`` file.
    :type filepath: str | None
    :param check_existence: Also verify the file exists on disk.
    :type check_existence: bool
    :param allow_none: Treat ``None`` as valid.
    :type allow_none: bool
    :returns: See :func:`is_filepath_valid`.
    :rtype: bool | tuple[bool, bool]
    """
    return is_filepath_valid(
        filepath=filepath,
        valid_extensions=USD_EXTS,
        check_existence=check_existence,
        allow_none=allow_none,
    )
