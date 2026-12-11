"""Stage 1 controller launch defaults."""
from rby1_mobile_manipulation.launch_config import controller_launch


def generate_launch_description():
    return controller_launch(stage=1)
