# Aidin FTS Interface

## Overview

Aidin FTS Interface is a ROS package designed for communication with Aidin Force/Torque Sensors (FTS). This package supports various communication protocols, with a particular focus on CAN communication for reading and processing FTS data.

## Key Features

- Support for multiple communication protocols (currently implemented for IXXAT CAN)
- Real-time force/torque data reading
- Acceleration data reading (linear and angular)
- Sensor zero-setting functionality
- Data publishing through ROS topics

## Install Prerequisites

- ROS (Melodic or newer recommended)
- python-can
  ```
  sudo apt-get install python3-can
  ```
- numpy
  ```
  sudo apt-get install python3-numpy
  ```
- ixxat socketcan driver:
  [SocketCAN for IXXAT USB-CAN V2](https://www.hms-networks.com/p/1-01-0281-12001-ixxat-usb-to-can-v2-compact?tab=tab-support#related_documents)
  Install the driver 'ix_usb_can' in 'socketcan-linux' in above link. Please refer to the README.md file in the driver package to install the driver.


## Installation

1. Navigate to the `src` directory of your ROS workspace.
2. Clone this package.
3. Move to the workspace root directory and build:
   ```
   cd ..
   catkin_make
   ```
4. Source the setup file:
   ```
   source devel/setup.bash
   ```

## Usage

1. Start the CAN interface 

   Command in terminal
   ```
   sudo ip link set can0 type can bitrate 1000000
   sudo ip link set can0 up
   ```

   or execute the 'start_can.sh' file in the 'aidin_fts_interface' directory
   ```
   ./start_can.sh
   ```

2. Start the ROS master:
   ```
   roscore
   ```

3. Run the package:
   ```
   roslaunch aidin_fts_interface fts_interface.launch
   ```

4. Configure sensor model, communication type, channel, bitrate, etc. through the configuration file (`config/fts_list.yaml`).

5. To check the published topics:
   ```
   rostopic echo /{topic_name}/ft_data
   rostopic echo /{topic_name}/acc_data
   ```

   example)
   ```
   rostopic echo /AFT_1/ft_data
   rostopic echo /AFT_1/acc_data
   ```

## Configuration

The following parameters can be set in the `config/fts_list.yaml` file:

- `communication_type`: Type of communication (e.g., "ixxat_can")
- `model_name`: FTS model name
- `channel`: CAN channel
- `bitrate`: CAN bitrate
- `id`: List of sensor IDs (usally id is 1)
- `topic_name`: List of topic names

## Contact

For any inquiries, please contact 'dw.jung@aidinrobotics.co.kr'.