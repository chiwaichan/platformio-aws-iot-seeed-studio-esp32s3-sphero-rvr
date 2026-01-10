#!/bin/bash

# XIAO ESP32S3 Sphero RVR - Deployment Script
# This script handles installation, building, uploading, and monitoring

set -e  # Exit on error

# Colors for output
RED='\033[0;31m'
GREEN='\033[0;32m'
YELLOW='\033[1;33m'
BLUE='\033[0;34m'
NC='\033[0m' # No Color

# Function to print colored messages
print_info() {
    echo -e "${BLUE}[INFO]${NC} $1"
}

print_success() {
    echo -e "${GREEN}[SUCCESS]${NC} $1"
}

print_warning() {
    echo -e "${YELLOW}[WARNING]${NC} $1"
}

print_error() {
    echo -e "${RED}[ERROR]${NC} $1"
}

print_header() {
    echo ""
    echo -e "${GREEN}======================================${NC}"
    echo -e "${GREEN}$1${NC}"
    echo -e "${GREEN}======================================${NC}"
    echo ""
}

# Check if PlatformIO is installed
check_platformio() {
    print_header "Checking PlatformIO Installation"

    if command -v pio &> /dev/null; then
        print_success "PlatformIO is already installed"
        pio --version
        return 0
    else
        print_warning "PlatformIO is not installed"
        return 1
    fi
}

# Install PlatformIO
install_platformio() {
    print_header "Installing PlatformIO"

    # Check if Python is installed
    if ! command -v python3 &> /dev/null; then
        print_error "Python3 is not installed. Please install Python3 first."
        exit 1
    fi

    print_info "Installing PlatformIO via pip..."
    python3 -m pip install --upgrade pip
    python3 -m pip install --upgrade platformio

    print_success "PlatformIO installed successfully"
}

# Clean previous builds
clean_build() {
    print_header "Cleaning Previous Builds"

    if [ -d ".pio" ]; then
        print_info "Removing .pio directory..."
        rm -rf .pio
    fi

    print_success "Clean completed"
}

# Build the project
build_project() {
    print_header "Building Project"

    print_info "Running PlatformIO build..."
    pio run

    print_success "Build completed successfully"
}

# Upload filesystem (SPIFFS with certificates)
upload_filesystem() {
    print_header "Uploading Filesystem (Certificates)"

    if [ -d "data/certs" ]; then
        print_info "Uploading SPIFFS filesystem with certificates..."
        pio run --target uploadfs
        print_success "Filesystem upload completed"
    else
        print_warning "No data/certs directory found - skipping filesystem upload"
    fi
}

# Upload to board
upload_to_board() {
    print_header "Uploading to XIAO ESP32S3"

    # First upload filesystem (certificates for AWS IoT)
    upload_filesystem

    # Then upload firmware
    print_info "Uploading firmware..."
    pio run --target upload

    print_success "Upload completed successfully"
}

# Monitor serial output
monitor_serial() {
    print_header "Starting Serial Monitor"

    print_info "Opening serial monitor at 115200 baud..."
    print_info "Press Ctrl+C to exit"
    echo ""

    sleep 2
    pio device monitor --baud 115200
}

# Main deployment flow
main() {
    print_header "XIAO ESP32S3 Sphero RVR - Deployment"

    # Check and install PlatformIO if needed
    if ! check_platformio; then
        read -p "Would you like to install PlatformIO? (y/n) " -n 1 -r
        echo
        if [[ $REPLY =~ ^[Yy]$ ]]; then
            install_platformio
        else
            print_error "PlatformIO is required. Exiting."
            exit 1
        fi
    fi

    # Parse command line arguments
    CLEAN=false
    BUILD=true
    UPLOAD=true
    MONITOR=true

    while [[ $# -gt 0 ]]; do
        case $1 in
            --clean)
                CLEAN=true
                shift
                ;;
            --build-only)
                UPLOAD=false
                MONITOR=false
                shift
                ;;
            --upload-only)
                BUILD=false
                MONITOR=false
                shift
                ;;
            --monitor-only)
                BUILD=false
                UPLOAD=false
                shift
                ;;
            --no-monitor)
                MONITOR=false
                shift
                ;;
            --help)
                echo "Usage: $0 [OPTIONS]"
                echo ""
                echo "Options:"
                echo "  --clean         Clean previous builds before building"
                echo "  --build-only    Only build, don't upload or monitor"
                echo "  --upload-only   Only upload, don't build or monitor"
                echo "  --monitor-only  Only open serial monitor"
                echo "  --no-monitor    Build and upload but don't open monitor"
                echo "  --help          Show this help message"
                echo ""
                echo "Examples:"
                echo "  $0                    # Full deployment: build, upload, monitor"
                echo "  $0 --clean            # Clean, build, upload, monitor"
                echo "  $0 --build-only       # Just build the project"
                echo "  $0 --monitor-only     # Just open serial monitor"
                exit 0
                ;;
            *)
                print_error "Unknown option: $1"
                echo "Use --help for usage information"
                exit 1
                ;;
        esac
    done

    # Execute deployment steps
    if [ "$CLEAN" = true ]; then
        clean_build
    fi

    if [ "$BUILD" = true ]; then
        build_project
    fi

    if [ "$UPLOAD" = true ]; then
        upload_to_board
    fi

    if [ "$MONITOR" = true ]; then
        monitor_serial
    fi

    print_success "All operations completed successfully!"
}

# Run main function
main "$@"
