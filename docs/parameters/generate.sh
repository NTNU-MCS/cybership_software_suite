#!/usr/bin/env bash
# Regenerates the parameter pages from the schemas in <package>/params.
# Needs a sourced ROS 2 environment with generate_parameter_library.
set -euo pipefail
cd "$(dirname "${BASH_SOURCE[0]}")"

for schema in ../../cybership_*/params/*.yaml; do
    page="$(basename "$schema" .yaml).md"
    generate_parameter_library_markdown \
        --input_yaml_file "$schema" --output_markdown_file "$page" >/dev/null
    echo "$page"
done
