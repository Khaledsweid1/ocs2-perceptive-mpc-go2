#!/usr/bin/env bash
# setup.sh — reconstruct the buildable workspace this repo describes.
#
# It clones the three upstream projects at the exact commits our patches were
# generated against, applies the patches, and drops in the COLCON_IGNORE markers.
# It does NOT build (see the README for the colcon build + run steps).
#
# Usage:  ./scripts/setup.sh [<workspace_dir>]        (default: ~/ocs2_ws)
set -euo pipefail
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
WS="${1:-$HOME/ocs2_ws}"
SRC="$WS/src"
mkdir -p "$SRC"
cd "$SRC"

# repo  dir            url                                              commit
read_field() { awk -v k="$1" '$1==k{print $'"$2"'}' "$HERE/patches/UPSTREAM_COMMITS.txt"; }

clone_at() {  # <name> <url> <commit> <dir>
  local name="$1" url="$2" commit="$3" dir="$4"
  if [ -d "$dir/.git" ]; then
    echo "== $name already cloned at $dir, skipping clone"
  else
    echo "== cloning $name"
    git clone "$url" "$dir"
  fi
  git -C "$dir" fetch --all --tags --quiet || true
  git -C "$dir" checkout --quiet "$commit" || {
    echo "!! could not checkout $commit for $name — patch may not apply cleanly"; }
}

QC=$(read_field quadruped_ros2_control 2); QU=$(read_field quadruped_ros2_control 3)
OC=$(read_field ocs2_ros2 2);              OU=$(read_field ocs2_ros2 3)
GC=$(read_field grid_map 2);               GU=$(read_field grid_map 3)

clone_at "quadruped_ros2_control" "$QU" "$QC" "quadruped_ros2_control"
clone_at "ocs2_ros2"              "$OU" "$OC" "ocs2_ros2"
clone_at "grid_map"               "$GU" "$GC" "grid_map_src"
# quadruped_ros2_control pulls OCS2 + others as git submodules
git -C quadruped_ros2_control submodule update --init --recursive || true

echo "== applying patches"
git -C quadruped_ros2_control apply --3way "$HERE/patches/quadruped_ros2_control.patch"
git -C ocs2_ros2            apply --3way "$HERE/patches/ocs2_ros2.patch"
git -C grid_map_src         apply --3way "$HERE/patches/grid_map_sdf.patch"

echo "== dropping COLCON_IGNORE markers into grid_map (build only grid_map_sdf + core deps)"
while read -r rel; do
  [ -n "$rel" ] && touch "grid_map_src/$rel"
done < "$HERE/patches/grid_map_colcon_ignore.txt"

echo "== copying tooling into the workspace root ($WS)"
cp "$HERE"/tools/*.py "$WS"/ 2>/dev/null || true
cp "$HERE"/tools/launch/*.py "$WS"/ 2>/dev/null || true
cp "$HERE"/tools/config/*.yaml "$WS"/ 2>/dev/null || true
cp "$HERE"/tools/rviz/*.rviz "$WS"/ 2>/dev/null || true

cat <<EOF

Done. Next:
  cd $WS
  source /opt/ros/jazzy/setup.bash
  colcon build --symlink-install        # first build is long
  source install/setup.bash
See the README "Build & run" section for the launch + drive commands.
EOF
