# x3plus_setup

Boot strap scripts of my robot project.

## Project Description

The `x3plus_setup` project is designed to provide a set of bootstrap scripts for setting up the development environment and workspace for the X3Plus robot project. The goal of this project is to simplify the process of getting started with the X3Plus robot by automating the installation of necessary dependencies and configuration of the development environment.

## Project structure

![](docu/overview.png)

## Development Environment Setup

### Prerequisites

Before running the setup scripts, ensure that you have the following dependencies installed:

- Ubuntu 22.04 or later
- ROS 2 Humble Hawksbill

### Instructions

1. Clone the repository:

```bash
git clone https://github.com/cord-burmeister/x3plus_setup.git
cd x3plus_setup
```

2. Run the setup script for ROS 2 Humble:

```bash
bash bash/setup-humble.sh
```

## Running the Setup Scripts

The `x3plus_setup` project provides several setup scripts to configure different workspaces for the X3Plus robot. Below are the instructions for running each setup script:

### `bash/setup-humble.sh`

This script sets up the ROS 2 Humble environment and installs the necessary dependencies.

### `bash/setup-ws-bot.sh`

This script sets up the workspace for the X3Plus robot controller.

### `bash/setup-ws-gz.sh`

This script sets up the workspace for the X3Plus Gazebo simulation.

### `bash/setup-gazebo.sh`

This script installs the Gazebo version matching the active `ROS_DISTRO` environment variable:
Humble uses Gazebo Fortress, Jazzy uses Gazebo Harmonic, and Lyrical uses Gazebo Jetty.
Rolling uses Gazebo Harmonic. It can also
accept the ROS distro as an argument:

```bash
bash bash/setup-gazebo.sh jazzy
```

### `bash/setup-open-rmf.sh`

This script installs the Open-RMF binary packages for the installed ROS 2
distribution. It detects a single installation under `/opt/ros`, or accepts a
distribution argument when several ROS distributions are installed:

```bash
bash bash/setup-open-rmf.sh
bash bash/setup-open-rmf.sh jazzy
```

Supported distributions are Humble, Jazzy, Kilted, and Rolling.

### `bash/setup-open-rmf-demos.sh`

This script installs the Open-RMF demos package for the installed ROS 2
distribution. It detects a single installation under `/opt/ros`, or accepts a
distribution argument when several ROS distributions are installed:

```bash
bash bash/setup-open-rmf-demos.sh
bash bash/setup-open-rmf-demos.sh jazzy
```

If no binary demos package is available for a distribution, the script falls
back to building `rmf_demos` from source in `~/rmf_demos_ws` (override with
`RMF_DEMOS_WS`).

Supported distributions are Humble, Jazzy, Kilted, and Rolling.

### `bash/setup-ws-pit.sh`

This script sets up the workspace for the X3Plus development and cockpit environment.

To run any of these scripts, use the following command:

```bash
bash <script-name>.sh
```

Replace `<script-name>` with the name of the script you want to run.

## Project Structure and Components

The `x3plus_setup` project consists of the following components:

- `bash/`: Directory containing the setup scripts.
- `docu/`: Directory containing documentation files.
- `wsl/`: PowerShell scripts and documentation for WSL VM provisioning.
- `LICENSE`: License file for the project.
- `README.md`: This file, containing the project documentation.

## WSL Scripts

- Run a Bash script from a Windows host path inside an installed WSL
  distribution as that distribution's default user:

```powershell
powershell -NoProfile -File .\wsl\Invoke-WslBashScript.ps1 `
    -DistributionName "Ubuntu-22.04" `
    -UserName "root"
```

The script path defaults to `provisioning\hello-world.sh` in the repository.
Pass `-ScriptPath` to execute a different Windows host script in WSL.
The WSL user defaults to `root`; pass `-UserName` to execute as another user.

- Install-only WSL VM script documentation:
	- `wsl/CreateNewWslVMInstallOnly.md`

## Known Issues and Limitations

- The setup scripts are designed to work on Ubuntu 20.04 or later. Compatibility with other operating systems is not guaranteed.
- Some dependencies may require manual installation if they are not available through the package manager.

## Github Pages

The web site of the project can be found under

[Github Pages](https://cord-burmeister.github.io/x3plus_docs/)
