# Coordinated dependency checks

`.github/ci-dependencies.json` records immutable companion SDK commits for the
supported compatibility set. Update these snapshots when adopting companion
contract or diagnostic changes; branch names and unpublished package versions
are not used as compatibility identifiers.

Pull requests, main pushes and dispatches without ref overrides test this set.
Scheduled runs continue to test the latest companion `main` branches. The
`dependency_ref` and per-repository workflow dispatch inputs override snapshots.

The four entries select Hand and Transport for both Python and C++. Humble
and Jazzy build the Hand bindings in the Transport wheel from those sources,
check the 2.1.0 packages and exercise the virtual CAN FD adapter. This is a
Hand-only test build, not a distribution wheel. Use a full Transport wheel
for a workspace shared with the Arm driver.

Each ROS job records the source revisions, colcon logs, test results and coverage
in its artifact. The separate Web job runs the frontend tests and checks that
the bundled assets match the TypeScript sources.
