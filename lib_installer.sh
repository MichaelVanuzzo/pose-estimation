#!/bin/bash

# Default values for flags
install_k4a=false
install_mtw=false
install_panda=false

# Help function
help() {
    echo "Usage: ./lib_installer.sh [OPTION]..."
    echo "Build and install Azure Kinect, Xsens MTw, and Franka Emika Panda libraries."
    echo "Example: ./lib_installer.sh -a"
    echo "Example: ./lib_installer.sh --k4a --mtw"
    echo "  -k, --k4a                  install Azure Kinect libraries"
    echo "  -m, --mtw                  install Xsens MTw libraries"
    echo "  -p, --panda                install Franka Emika Panda libraries"
    echo "  -a, --all                  install all libraries"
    echo "  -h, --help                 display this help and exit"
    exit 1
}

# Get command line options
options=$(getopt -o kmpah --long k4a,mtw,panda,all,help -- "$@")

# Check if options are valid
if [ $? != 0 ]; then
    echo "Try \"./lib_installer.sh --help\" for more information."
    exit 1
fi

# Set flags
eval set -- "$options"

# Get flag values if any
while true; do
  case "$1" in
    -k | --k4a ) install_k4a=true; shift ;;
    -m | --mtw ) install_mtw=true; shift ;;
    -p | --panda ) install_panda=true; shift ;;
    -a | --all ) install_k4a=true; install_mtw=true; install_panda=true; shift ;;
    -h | --help ) help; shift ;;
    -- ) shift; break ;;
    * ) break ;;
  esac
done

# Check if any flag is set
if ! $install_k4a && ! $install_mtw && ! $install_panda; then
    echo "Nothing selected to be installed."
    echo "Try \"./lib_installer.sh --help\" for more information."
    exit 1
fi

# Azure Kinect
if $install_k4a; then
    tmp_folder=".tmp_lib_installer"
    mkdir -p $tmp_folder || true

    # Get Azure Kinect libraries
    wget http://ftp.de.debian.org/debian/pool/main/libs/libsoundio/libsoundio1_1.1.0-1_amd64.deb -P $tmp_folder
    wget https://packages.microsoft.com/ubuntu/18.04/prod/pool/main/k/k4a-tools/k4a-tools_1.4.1_amd64.deb -P $tmp_folder
    wget https://packages.microsoft.com/ubuntu/18.04/prod/pool/main/libk/libk4a1.4/libk4a1.4_1.4.1_amd64.deb -P $tmp_folder
    wget https://packages.microsoft.com/ubuntu/18.04/prod/pool/main/libk/libk4a1.4-dev/libk4a1.4-dev_1.4.1_amd64.deb -P $tmp_folder
    wget https://packages.microsoft.com/ubuntu/18.04/prod/pool/main/libk/libk4abt1.1/libk4abt1.1_1.1.2_amd64.deb -P $tmp_folder
    wget https://packages.microsoft.com/ubuntu/18.04/prod/pool/main/libk/libk4abt1.1-dev/libk4abt1.1-dev_1.1.2_amd64.deb -P $tmp_folder

    # Install Azure Kinect libraries
    sudo dpkg -i $tmp_folder/libsoundio1_1.1.0-1_amd64.deb
    sudo dpkg -i $tmp_folder/k4a-tools_1.4.1_amd64.deb
    sudo dpkg -i $tmp_folder/libk4a1.4_1.4.1_amd64.deb
    sudo dpkg -i $tmp_folder/libk4a1.4-dev_1.4.1_amd64.deb
    sudo dpkg -i $tmp_folder/libk4abt1.1_1.1.2_amd64.deb
    sudo dpkg -i $tmp_folder/libk4abt1.1-dev_1.1.2_amd64.deb

    # Set K4A rules
    k4a_rules_path="/etc/udev/rules.d/99-k4a.rules"
    if [ ! -f $k4a_rules_path ]; then
        sudo touch $k4a_rules_path

        echo "# Bus 002 Device 116: ID 045e:097a Microsoft Corp.  - Generic Superspeed USB Hub" | sudo tee -a $k4a_rules_path
        echo "# Bus 001 Device 015: ID 045e:097b Microsoft Corp.  - Generic USB Hub" | sudo tee -a $k4a_rules_path
        echo "# Bus 002 Device 118: ID 045e:097c Microsoft Corp.  - Azure Kinect Depth Camera" | sudo tee -a $k4a_rules_path
        echo "# Bus 002 Device 117: ID 045e:097d Microsoft Corp.  - Azure Kinect 4K Camera" | sudo tee -a $k4a_rules_path
        echo "# Bus 001 Device 016: ID 045e:097e Microsoft Corp.  - Azure Kinect Microphone Array" | sudo tee -a $k4a_rules_path
        echo "" | sudo tee -a $k4a_rules_path
        echo "BUS!=\"usb\", ACTION!=\"add\", SUBSYSTEM!==\"usb_device\", GOTO=\"k4a_logic_rules_end\"" | sudo tee -a $k4a_rules_path
        echo "" | sudo tee -a $k4a_rules_path
        echo "ATTRS{idVendor}==\"045e\", ATTRS{idProduct}==\"097a\", MODE=\"0666\", GROUP=\"plugdev\"" | sudo tee -a $k4a_rules_path
        echo "ATTRS{idVendor}==\"045e\", ATTRS{idProduct}==\"097b\", MODE=\"0666\", GROUP=\"plugdev\"" | sudo tee -a $k4a_rules_path
        echo "ATTRS{idVendor}==\"045e\", ATTRS{idProduct}==\"097c\", MODE=\"0666\", GROUP=\"plugdev\"" | sudo tee -a $k4a_rules_path
        echo "ATTRS{idVendor}==\"045e\", ATTRS{idProduct}==\"097d\", MODE=\"0666\", GROUP=\"plugdev\"" | sudo tee -a $k4a_rules_path
        echo "ATTRS{idVendor}==\"045e\", ATTRS{idProduct}==\"097e\", MODE=\"0666\", GROUP=\"plugdev\"" | sudo tee -a $k4a_rules_path
        echo "" | sudo tee -a $k4a_rules_path
        echo "LABEL=\"k4a_logic_rules_end\"" | sudo tee -a $k4a_rules_path
    fi

    rm -rf $tmp_folder
fi

# Xsens MTw
if $install_mtw; then
    tmp_folder=".tmp_lib_installer"
    mkdir -p "$tmp_folder" || true

    # Get Xsens MTw libraries
    if ! wget https://www.xsens.com/hubfs/Downloads/Software/MTSS/Releases/2022.0.0/MT_Software_Suite_linux-x64_2022.0_b7085_r119802.tar.gz -P "$tmp_folder"; then
        echo "Automatic download of Xsens MT Software Suite failed."
        echo "Please download the Linux archive manually from https://www.xsens.com/software-downloads"
        rm -rf "$tmp_folder"
        exit 1
    fi
    tar -zxvf "$tmp_folder/MT_Software_Suite_linux-x64_2022.0_b7085_r119802.tar.gz" -C "$tmp_folder"

    # Install dependencies
    sudo apt update
    sudo apt install sharutils -y

    # Install Xsens MTw libraries
    echo -ne "\n" | bash "$tmp_folder/MT_Software_Suite_linux-x64_2022.0/mfmsdk_linux-x64_2022.0.sh"
    sudo ldconfig /usr/local/xsens
    echo -ne "\n" | bash "$tmp_folder/MT_Software_Suite_linux-x64_2022.0/mtsdk_linux-x64_2022.0.sh"
    sudo ldconfig /usr/local/xsens

    # Set custom rules
    custom_rules_path="/etc/udev/rules.d/99-custom.rules"
    if [ ! -f "$custom_rules_path" ]; then
        sudo touch "$custom_rules_path"

        echo "SUBSYSTEM==\"tty\", ATTRS{idVendor}==\"2639\", ACTION==\"add\", GROUP=\"dialout\", MODE=\"0660\"" | sudo tee -a "$custom_rules_path"
    fi

    rm -rf "$tmp_folder"
fi

# Franka Emika Panda
if $install_panda; then
    # Follow the instructions provided in https://frankaemika.github.io/docs/installation_linux.html
    tmp_folder=".tmp_lib_installer"
    mkdir -p "$tmp_folder" || true

    sudo apt remove "*libfranka*" -y
    sudo apt install build-essential cmake git libpoco-dev libeigen3-dev -y

    (
        cd "$tmp_folder" || exit 1
        git clone --recursive https://github.com/frankaemika/libfranka
        cd libfranka || exit 1
        git checkout 0.9.2
        git submodule update

        mkdir -p build
        cd build || exit 1
        cmake -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTS=OFF ..
        cmake --build .

        cpack -G DEB
        sudo dpkg -i libfranka*.deb
    )

    rm -rf "$tmp_folder"
fi

exit 0
