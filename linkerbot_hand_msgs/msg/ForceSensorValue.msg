# One sensor's raw values; present=false means absent, never synthetic zeros.
string sensor_name
bool present
# Element count and components per element (xyz uses 3; scalars use 1).
uint32 element_count
uint8 component_count
float64[] raw
# One validity flag per element, not per scalar component.
bool[] valid_values
# Empty means unknown. Values are not converted to these units by ROS.
string unit
string encoding
