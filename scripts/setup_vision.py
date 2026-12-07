"""Download the versioned model; does not open a camera or motor port."""
import argparse

from orca_core.vision.assets import download_model
from orca_core.vision.tracking import load_settings


def main():
    parser = argparse.ArgumentParser(description='Install the local hand tracking model')
    parser.add_argument('--settings', default='vision_teleop.json')
    args = parser.parse_args()
    settings = load_settings(args.settings)
    digest = download_model(settings['model_path'])
    print(f'Model: {settings["model_path"]}\nSHA256: {digest}')


if __name__ == '__main__':
    main()
