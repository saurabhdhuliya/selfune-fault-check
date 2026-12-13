"""Download the G1 model and walking policy from Unitree's repo (BSD-3-Clause) into ./assets.

Only the files this example needs are checked out (about 30 MB).
"""
import os
import subprocess

HERE = os.path.dirname(os.path.abspath(__file__))
DEST = os.path.join(HERE, "assets", "unitree_rl_gym")
REPO = "https://github.com/unitreerobotics/unitree_rl_gym.git"
PATHS = ["/LICENSE", "/resources/robots/g1_description/", "/deploy/pre_train/g1/", "/deploy/deploy_mujoco/configs/"]


def main():
    if os.path.exists(os.path.join(DEST, "deploy", "pre_train", "g1", "motion.pt")):
        print("assets already present:", DEST)
        return
    os.makedirs(os.path.dirname(DEST), exist_ok=True)
    run = lambda *a, **k: subprocess.run(list(a), check=True, **k)
    run("git", "clone", "--depth", "1", "--filter=blob:none", "--sparse", REPO, DEST)
    run("git", "-C", DEST, "sparse-checkout", "set", "--no-cone", *PATHS)
    print("done:", DEST)


if __name__ == "__main__":
    main()
