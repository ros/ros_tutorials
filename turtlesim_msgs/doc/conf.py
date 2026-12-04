# Copyright 2026 Open Source Robotics Foundation, Inc.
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

# Configuration file for the Sphinx documentation builder.
#
# This file only contains a selection of the most common options. For a full
# list see the documentation:
# https://www.sphinx-doc.org/en/master/usage/configuration.html

# -- General configuration ---------------------------------------------------

extensions = [
    'sphinx_rtd_theme',
]

source_suffix = '.rst'
master_doc = 'index'

# rosdoc2 adds these files to the documentation: they would duplicate the pages
# of this package.
exclude_patterns = ['user_docs', 'user_docs.rst', 'user_docs_tutorials.rst',
                    '__readme_include.rst']

# -- Project information -----------------------------------------------------

project = 'turtlesim_msgs'
copyright = '2026, Open Source Robotics Foundation, Inc.'  # noqa: A001
author = 'Alejandro Hernandez'

pygments_style = 'sphinx'

# -- Options for HTML output -------------------------------------------------

html_theme = 'sphinx_rtd_theme'
htmlhelp_basename = 'turtlesim_msgs_doc'
