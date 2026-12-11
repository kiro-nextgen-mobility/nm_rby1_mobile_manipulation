# Source in a separate process for the isolated Nav2 Python environment.
RBY1_THOR_ENV_MODE=navigation source "$(dirname -- "${BASH_SOURCE[0]}")/environment.bash"
