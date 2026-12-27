# Stands in for xacro (#434): fails as xacro does when a `$(find pkg)` in the
# URDF names a package that is not installed. `--broken` fails another way.
if [ "$1" = "--broken" ]; then
    echo "error: No such file or directory: robot.urdf.xacro" >&2
    exit 2
fi
echo "error: <class 'ament_index_python.packages.PackageNotFoundError'>: \"package '$1' not found, searching: ['/opt/ros/humble']\"" >&2
echo "when instantiating macro: sensor_kit_macro (/ws/share/kit_description/urdf/sensor_kit.xacro)" >&2
echo "in file: /ws/share/kit_description/urdf/sensors.xacro" >&2
echo "included from: /ws/share/vehicle_description/urdf/vehicle.xacro" >&2
exit 2
