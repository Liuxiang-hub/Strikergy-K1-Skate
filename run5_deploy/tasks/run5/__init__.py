from .run5 import Run5HardwareControllerCfg

from booster_deploy.utils.registry import register_task


register_task("run5_hw", Run5HardwareControllerCfg())
