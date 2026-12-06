#!/bin/sh
# Run from the extracted source archive; system Python matches the ROS underlay.
set -eu
if [ "$#" -ne 1 ]; then
    echo "usage: sh install.sh NEW_VENV_DIRECTORY" >&2
    exit 2
fi
here=$(CDPATH='' cd -- "$(dirname -- "$0")" && pwd)
if [ ! -f "$here/deploy/__init__.py" ]; then
    echo "Build and extract the archive first: python3 -m deploy.build_archive robot-deploy.tar.gz" >&2
    exit 2
fi
if [ -e "$1" ]; then
    echo "Choose a new venv directory: $1 already exists" >&2
    exit 2
fi
/usr/bin/python3 -m venv --system-site-packages "$1"
"$1/bin/python" -m pip install --no-index --no-build-isolation "$here"
"$1/bin/python" -I -c 'from vision import detect; from deploy.replay import replay; from visual_nav.policy import Policy; Policy.load()'
"$1/bin/python" -I -m deploy.verify
