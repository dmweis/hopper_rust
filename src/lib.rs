#![doc = include_str!("../README.md")]

pub mod audio_transcribe;
pub mod body_controller;
#[cfg(target_os = "linux")]
pub mod camera;
pub mod configuration;
pub mod error;
pub mod face;
pub mod face_tracking;
mod hexapod;
pub mod high_five;
pub mod hopper_body_config;
pub mod ik_controller;
pub mod imu;
pub mod ioc_container;
pub mod lidar;
pub mod logging;
pub mod mapping_client;
pub mod monitoring;
pub mod motion_controller;
pub mod navigation;
pub mod odometry;
pub mod openai;
pub mod sensors;
pub mod speech;
pub mod udp_remote;
pub mod utilities;
pub mod web;
pub mod zenoh_remotes;

use once_cell::sync::Lazy;
use prost_reflect::DescriptorPool;

static FILE_DESCRIPTOR_SET: &[u8] =
    include_bytes!(concat!(env!("OUT_DIR"), "/file_descriptor_set.bin"));

static DESCRIPTOR_POOL: Lazy<DescriptorPool> = Lazy::new(|| {
    DescriptorPool::decode(FILE_DESCRIPTOR_SET).expect("Failed to load file descriptor set")
});

/// protobuf
pub mod foxglove {
    #![allow(non_snake_case)]
    // The upstream .proto comments hold matrix diagrams in ```ignore blocks.
    #![allow(rustdoc::invalid_rust_codeblocks)]
    include!(concat!(env!("OUT_DIR"), "/foxglove.rs"));
}

pub mod hopper {
    #![allow(non_snake_case)]
    include!(concat!(env!("OUT_DIR"), "/hopper.rs"));
}
