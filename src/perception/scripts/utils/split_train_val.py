import random
import shutil
from pathlib import Path
from typing import Tuple


def split_dataset(
        img_dir: Path,
        output_dir: Path,
        train_ratio: float = 0.7,
        val_ratio: float = 0.2,
        test_ratio: float = 0.1,
        seed: int = 42,
) -> Tuple[int, int, int]:
    """Split images into train/val/test folders.

    Args:
        img_dir: Source directory containing images.
        output_dir: Destination directory in which *Train*, *Validation*, and *Test* folders will be created.
        train_ratio: Fraction of images that go to the training set.
        val_ratio: Fraction that goes to the validation set.
        test_ratio: Fraction that goes to the test set.
        seed: Random seed for reproducibility.

    Returns:
        A tuple with the counts of (train_images, val_images, test_images).
    """
    total = train_ratio + val_ratio + test_ratio
    if abs(total - 1.0) > 1e-6:
        raise ValueError(
            f"Ratios must sum to 1.0 (got {train_ratio}+{val_ratio}+{test_ratio}={total})"
        )

    random.seed(seed)

    # Create output directories
    output_dir.mkdir(parents=True, exist_ok=True)
    for split in ("Train", "Validation", "Test"):
        (output_dir / split).mkdir(parents=True, exist_ok=True)

    # Gather all image paths
    all_imgs = sorted(
        [p for p in img_dir.glob("*") if p.suffix.lower() in {".jpg", ".jpeg", ".png"}]
    )
    random.shuffle(all_imgs)

    # --- compute split sizes -----------------------------------------------
    n_total = len(all_imgs)
    n_train = int(n_total * train_ratio)
    n_val = int(n_total * val_ratio)

    train_imgs = all_imgs[:n_train]
    val_imgs = all_imgs[n_train: n_train + n_val]
    test_imgs = all_imgs[n_train + n_val:]

    # --- move files ---------------------------------------------------------
    for img in train_imgs:
        shutil.move(str(img), str(output_dir / "Train" / img.name))
    for img in val_imgs:
        shutil.move(str(img), str(output_dir / "Validation" / img.name))
    for img in test_imgs:
        shutil.move(str(img), str(output_dir / "Test" / img.name))

    return len(train_imgs), len(val_imgs), len(test_imgs)


if __name__ == "__main__":
    # Example usage
    img_dir = Path("/home/yujuan/traffic_light_dataset")
    output_dir = img_dir / "images"  # creates images/Train, images/Validation, images/Test

    n_train, n_val, n_test = split_dataset(
        img_dir=img_dir,
        output_dir=output_dir,
        train_ratio=0.7,
        val_ratio=0.2,
        test_ratio=0.1,
        seed=42,
    )

    print(
        f"Done: {n_train} training images, {n_val} validation images, {n_test} test images."
    )
