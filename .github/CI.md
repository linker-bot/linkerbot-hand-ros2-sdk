# Coordinated dependency checks

For pull requests, pushes to `main`, scheduled runs and manual runs without
overrides, the dependency job resolves the default branch (`HEAD`) of each
public Hand and Transport repository, for both Python and C++. It does this
once per run. Humble and Jazzy check out the same four commit SHAs.

Only a `release/*` pull request **from the official repository itself**
prefers a branch with the exact same name in each SDK repository. If that
branch is absent, that SDK uses its default branch. A failed remote lookup
stops the run. Forks and other branches cannot opt into this behavior.

To reproduce a run, copy the four SHAs from its resolution log or
`sources.log` artifact into the manual inputs `transport_ref`, `hand_ref`,
`transport_cpp_ref` and `hand_cpp_ref`. A repository-specific input takes
precedence over the shared `dependency_ref`. Each accepts a full SHA, branch
or tag. Use `dependency_owner` for public forks. An unavailable explicit ref
fails the run instead of falling back to a different revision.

The ROS jobs build the Hand bindings in Transport, check that the installed
packages match the wheels just built, and exercise the virtual CAN FD adapter.
These source builds can test newer SDK versions. Release checks using
`bash tests/docker/run.sh jazzy --wheels DIR` and the ROS package dependencies require
Hand and Transport 2.1.1 together. The CI build only includes Hand bindings;
use a full Transport wheel for a workspace shared with the Arm driver.

Each ROS job records the source revisions, colcon logs, test results and coverage
in its artifact. The separate Web job runs the frontend tests and checks that
the bundled assets match the TypeScript sources.
