#!/usr/bin/env bash
# Makes the model and the pictures of the city hall scene from the public point cloud and the two course videos.
# Usage: make_all.sh CLOUD.pcd VIDEO_1 VIDEO_2 WORK_DIR
set -euo pipefail
if [ $# -ne 4 ]; then
    sed -n '2,3p' "$0"
    exit 1
fi
here=$(cd "$(dirname "$0")" && pwd)
cloud=$(realpath "$1"); video_1=$(realpath "$2"); video_2=$(realpath "$3")
mkdir -p "$4/frames" "$4/materials"
work=$(realpath "$4")
target=$here/../../Assets/vtc_unity
cd "$here"

[ -f "$work/city_hall.npz" ] || python3 crop_cloud.py "$cloud" "$work/city_hall.npz"
[ -f "$work/building_points.npz" ] || python3 building_views.py "$work/city_hall.npz" "$work"
# Moments [s] that show the materials without people or number plates in the cut-out part.
python3 sharp_frames.py "$video_1" "$work/frames/a" 620 732 760
python3 sharp_frames.py "$video_2" "$work/frames/b" 632 648 720
python3 make_materials.py "$work/frames" "$work/materials"
python3 build_city_hall.py "$work/building_points.npz" "$work"
python3 make_ground_texture.py "$work/building_points.npz" "$work/materials" "$work"
python3 check_city_hall.py "$work/building_points.npz" "$work"

mkdir -p "$target/CityHall" "$target/Local"
cp "$work/city_hall.bytes" "$target/CityHall/"
cp "$work/ground_texture.png" "$work/materials/hedge.png" "$target/Local/"   # from the videos, not in Git
echo "Next: in Unity, Arcanain > Build city hall scan scene"
