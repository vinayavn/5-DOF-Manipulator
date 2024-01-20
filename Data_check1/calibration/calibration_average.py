import yaml
import numpy as np

# matrix from ros2 node: ros2 topic echo /camera/color/camera_info
factory_k_matrix = np.array([[902.187744140625, 0, 662.3499755859375],
                            [0.0, 902.391357421875, 372.2278747558594],
                            [0.0, 0.0, 1.0]])

# File paths of the uploaded YAML files
file_paths = [
    "/home/student_pm/armlab-w-24/Data_check1/calibration/cal-1.yaml",
    "/home/student_pm/armlab-w-24/Data_check1/calibration/cal-2.yaml",
    "/home/student_pm/armlab-w-24/Data_check1/calibration/cal-3.yaml",
    "/home/student_pm/armlab-w-24/Data_check1/calibration/cal-4.yaml",
    "/home/student_pm/armlab-w-24/Data_check1/calibration/cal-5.yaml",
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
    print(f"{mean_matrix}\n")
    
    # difference between average matrix and factory matrix
    difference_matrix = abs(factory_k_matrix - mean_matrix)
    print("Difference between Matrix:")
    print(difference_matrix)
