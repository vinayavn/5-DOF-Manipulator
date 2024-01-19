import yaml
import numpy as np

# File paths of the uploaded YAML files
file_paths = [
    "./cal-1.yaml",
    "./cal-2.yaml",
    "./cal-3.yaml",
    "./cal-4.yaml",
    "./cal-5.yaml",
]


def extract_camera_matrix(file_path):
    """Extracts the camera matrix from a YAML file.

    Returns:
        List: list contains all camera_matrix
    """
    with open(file_path, "r") as file:
        data = yaml.safe_load(file)
        camera_matrix_data = data.get("camera_matrix", {}).get("data", [])

        # check data form
        if len(camera_matrix_data) == 9:
            return np.array(camera_matrix_data).reshape(3, 3)
        else:
            return None


if __name__ == "__main__":
    # Extracting camera matrices from each file
    camera_matrices = [extract_camera_matrix(path) for path in file_paths]

    # Stack the matrices and calculate the mean
    mean_matrix = np.mean(np.stack(camera_matrices), axis=0)
    print("Average Camera Matrix:")
    print(mean_matrix)
