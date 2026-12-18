"""Inference only. Preserve the observation and action layout of rough_model_7850."""

from hashlib import sha256
from io import BytesIO
from pathlib import Path
from urllib.request import urlopen

import torch
from torch import nn

REVISION = "f201692a5519e6e6ed058637ce93a2f603f016f2"
NAME = "rough_model_7850.pt"
URL = f"https://raw.githubusercontent.com/Zhefan-Xu/isaac-go2-ros2/{REVISION}/ckpts/unitree_go2/{NAME}"
SHA256 = "d435f46dcf2d614cad28e21e033b34d6036d079924e1746530a36f2fba2315bd"
CHECKPOINT = Path(__file__).parent / ".cache" / NAME


def load_actor(device: str, checkpoint: Path = CHECKPOINT) -> nn.Module:
    """Fetch only the original weights, checking both downloads and cached files."""
    cached = checkpoint.is_file()
    if cached:
        payload = checkpoint.read_bytes()
    else:
        print(f"Downloading {URL}", flush=True)
        with urlopen(URL, timeout=60) as response:
            payload = response.read()
    if sha256(payload).hexdigest() != SHA256:
        raise ValueError(f"SHA-256 mismatch for {checkpoint if cached else URL}")
    if not cached:
        checkpoint.parent.mkdir(exist_ok=True, parents=True)
        checkpoint.write_bytes(payload)

    state = torch.load(BytesIO(payload), map_location="cpu", weights_only=True)["model_state_dict"]
    actor = nn.Sequential(
        nn.Linear(235, 512), nn.ELU(),
        nn.Linear(512, 256), nn.ELU(),
        nn.Linear(256, 128), nn.ELU(),
        nn.Linear(128, 12),
    )
    actor.load_state_dict({k.removeprefix("actor."): v for k, v in state.items() if k.startswith("actor.")})
    return actor.to(device).eval()


def observation(data, scanner, command: torch.Tensor, previous: torch.Tensor) -> torch.Tensor:
    """48 proprioceptive/command values followed by the 17 × 11 terrain scan."""
    heights = scanner.pos_w.torch[:, 2:3] - scanner.ray_hits_w.torch[..., 2] - 0.5
    return torch.cat((
        data.root_lin_vel_b.torch, data.root_ang_vel_b.torch, data.projected_gravity_b.torch, command,
        data.joint_pos.torch - data.default_joint_pos.torch,
        data.joint_vel.torch - data.default_joint_vel.torch,
        previous, heights.clamp(-1.0, 1.0),
    ), dim=1)


if __name__ == "__main__":
    with torch.inference_mode():
        actions = load_actor("cpu")(torch.zeros(1, 235))
        if actions.shape != (1, 12) or not actions.isfinite().all():
            raise RuntimeError("Unexpected Go2 policy output")
        print(f"Verified {CHECKPOINT} and ran one CPU inference (235 -> 12).")
