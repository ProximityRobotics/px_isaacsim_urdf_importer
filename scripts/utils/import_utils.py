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


"""Import utility. Currently only dynamic class import."""

import importlib


def import_class(class_path: str) -> type:
    """Dynamically import a class from a given module path. 

    :param class_path: The full dotted path to the class,
        e.g. ``'module.submodule.ClassName'``.
    :type class_path: str
    :returns: The imported class.
    :rtype: type
    :raises ImportError: If the module cannot be imported.
    :raises AttributeError: If the class does not exist in the module.
    """
    try:
        module_name, class_name = class_path.rsplit(".", 1)
        return getattr(importlib.import_module(module_name), class_name)
    except (ImportError, AttributeError) as e:
        raise ImportError(
            f"Could not import class '{class_name}' from module '{module_name}'."
        ) from e
