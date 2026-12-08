"""Multi-Unibot configuration controllers (Dog and Claw quadrupeds)."""
from .dog_quadruped import DogQuadrupedConfig
from .claw_quadruped import ClawQuadrupedConfig

CONFIG_REGISTRY = {
    'dog': DogQuadrupedConfig,
    'claw': ClawQuadrupedConfig,
}


def create_config(name: str):
    key = name.lower().strip()
    if key not in CONFIG_REGISTRY:
        raise ValueError(f'Unknown configuration "{name}". Available: {list(CONFIG_REGISTRY)}')
    return CONFIG_REGISTRY[key]()
