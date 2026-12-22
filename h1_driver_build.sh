#!/bin/bash

# Copyright (c) 2026-2026 Adorno-Lab software developments
#
#    This file is part of sas_robot_driver_unitree_h1.
#
#    This is free software: you can redistribute it and/or modify
#    it under the terms of the GNU Lesser General Public License as published by
#    the Free Software Foundation, either version 3 of the License, or
#    (at your option) any later version.
#
#    This software is distributed in the hope that it will be useful,
#    but WITHOUT ANY WARRANTY; without even the implied warranty of
#    MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
#    GNU Lesser General Public License for more details.
#
#    You should have received a copy of the GNU Lesser General Public License
#    along with this software.  If not, see <https://www.gnu.org/licenses/>.
#
# ################################################################
#
#   Author: Daniel S. J. Derwent, email: daniel.derwent@manchester.ac.uk
#
# ################################################################

# Build the recommended user image by default, or pass "dev" to build
# the bind-mount-friendly development image.
set -eu

image_type="${1:-user}"
if [ "$#" -gt 1 ]; then
    echo "Usage: $0 [user|dev]" >&2
    exit 2
fi

case "$image_type" in
    user)
        dockerfile="docker/Dockerfile.user"
        image="sas_robot_driver_unitree_h1:latest"
        ;;
    dev)
        dockerfile="docker/Dockerfile.dev"
        image="sas_robot_driver_unitree_h1:dev"
        ;;
    *)
        echo "Usage: $0 [user|dev]" >&2
        exit 2
        ;;
esac

if [ "$image_type" = "user" ] && [ -n "${H1_DRIVER_COMMIT:-}" ]; then
    set -- --build-arg "H1_DRIVER_COMMIT=${H1_DRIVER_COMMIT}"
else
    set --
fi

docker build "$@" -t "$image" -f "$dockerfile" .