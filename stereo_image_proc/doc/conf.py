# Copyright 2024 Open Source Robotics Foundation, Inc.
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.


# Sphinx configuration for the stereo_image_proc package documentation.
#
# This file is not used directly: rosdoc2 exec()s it from a generated conf.py
# and then adds (or overrides) settings such as the project name, the version
# (both taken from package.xml), the theme and the breathe/exhale configuration
# used for the C++ API. Build the documentation with:
#
#   rosdoc2 build --package-path <path-to-this-package>

# -- General configuration ---------------------------------------------------

extensions = [
    'sphinx_rtd_theme',
]

source_suffix = '.rst'
master_doc = 'index'

# rosdoc2 copies this directory a second time under 'user_docs/' and generates
# 'user_docs.rst' / '__readme_include.rst' wrappers for packages that do not
# ship their own index. This one does, and index.rst already links the
# tutorials and the API reference, so exclude the duplicate tree.
exclude_patterns = ['user_docs', 'user_docs.rst', 'user_docs_tutorials.rst',
                    '__readme_include.rst']

project = 'stereo_image_proc'
copyright = '2008-2024, Open Source Robotics Foundation, Inc.'  # noqa: A001
author = 'Open Source Robotics Foundation, Inc.'

pygments_style = 'sphinx'

# -- Options for HTML output -------------------------------------------------

html_theme = 'sphinx_rtd_theme'
htmlhelp_basename = 'stereo_image_proc_doc'
