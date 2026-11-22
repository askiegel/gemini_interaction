#[cfg(feature = "serde")]
use serde::{Deserialize, Serialize};


#[link(name = "mini_pupper_interfaces__rosidl_typesupport_c")]
extern "C" {
    fn rosidl_typesupport_c__get_message_type_support_handle__mini_pupper_interfaces__msg__Matrix3x4() -> *const std::ffi::c_void;
}

#[link(name = "mini_pupper_interfaces__rosidl_generator_c")]
extern "C" {
    fn mini_pupper_interfaces__msg__Matrix3x4__init(msg: *mut Matrix3x4) -> bool;
    fn mini_pupper_interfaces__msg__Matrix3x4__Sequence__init(seq: *mut rosidl_runtime_rs::Sequence<Matrix3x4>, size: usize) -> bool;
    fn mini_pupper_interfaces__msg__Matrix3x4__Sequence__fini(seq: *mut rosidl_runtime_rs::Sequence<Matrix3x4>);
    fn mini_pupper_interfaces__msg__Matrix3x4__Sequence__copy(in_seq: &rosidl_runtime_rs::Sequence<Matrix3x4>, out_seq: *mut rosidl_runtime_rs::Sequence<Matrix3x4>) -> bool;
}

// Corresponds to mini_pupper_interfaces__msg__Matrix3x4
#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]


// This struct is not documented.
#[allow(missing_docs)]

#[repr(C)]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct Matrix3x4 {

    // This member is not documented.
    #[allow(missing_docs)]
    pub row1: [f64; 4],


    // This member is not documented.
    #[allow(missing_docs)]
    pub row2: [f64; 4],


    // This member is not documented.
    #[allow(missing_docs)]
    pub row3: [f64; 4],

}



impl Default for Matrix3x4 {
  fn default() -> Self {
    unsafe {
      let mut msg = std::mem::zeroed();
      if !mini_pupper_interfaces__msg__Matrix3x4__init(&mut msg as *mut _) {
        panic!("Call to mini_pupper_interfaces__msg__Matrix3x4__init() failed");
      }
      msg
    }
  }
}

impl rosidl_runtime_rs::SequenceAlloc for Matrix3x4 {
  fn sequence_init(seq: &mut rosidl_runtime_rs::Sequence<Self>, size: usize) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { mini_pupper_interfaces__msg__Matrix3x4__Sequence__init(seq as *mut _, size) }
  }
  fn sequence_fini(seq: &mut rosidl_runtime_rs::Sequence<Self>) {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { mini_pupper_interfaces__msg__Matrix3x4__Sequence__fini(seq as *mut _) }
  }
  fn sequence_copy(in_seq: &rosidl_runtime_rs::Sequence<Self>, out_seq: &mut rosidl_runtime_rs::Sequence<Self>) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { mini_pupper_interfaces__msg__Matrix3x4__Sequence__copy(in_seq, out_seq as *mut _) }
  }
}

impl rosidl_runtime_rs::Message for Matrix3x4 {
  type RmwMsg = Self;
  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> { msg_cow }
  fn from_rmw_message(msg: Self::RmwMsg) -> Self { msg }
}

impl rosidl_runtime_rs::RmwMessage for Matrix3x4 where Self: Sized {
  const TYPE_NAME: &'static str = "mini_pupper_interfaces/msg/Matrix3x4";
  fn get_type_support() -> *const std::ffi::c_void {
    // SAFETY: No preconditions for this function.
    unsafe { rosidl_typesupport_c__get_message_type_support_handle__mini_pupper_interfaces__msg__Matrix3x4() }
  }
}


#[link(name = "mini_pupper_interfaces__rosidl_typesupport_c")]
extern "C" {
    fn rosidl_typesupport_c__get_message_type_support_handle__mini_pupper_interfaces__msg__Command() -> *const std::ffi::c_void;
}

#[link(name = "mini_pupper_interfaces__rosidl_generator_c")]
extern "C" {
    fn mini_pupper_interfaces__msg__Command__init(msg: *mut Command) -> bool;
    fn mini_pupper_interfaces__msg__Command__Sequence__init(seq: *mut rosidl_runtime_rs::Sequence<Command>, size: usize) -> bool;
    fn mini_pupper_interfaces__msg__Command__Sequence__fini(seq: *mut rosidl_runtime_rs::Sequence<Command>);
    fn mini_pupper_interfaces__msg__Command__Sequence__copy(in_seq: &rosidl_runtime_rs::Sequence<Command>, out_seq: *mut rosidl_runtime_rs::Sequence<Command>) -> bool;
}

// Corresponds to mini_pupper_interfaces__msg__Command
#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]

/// Horizontal velocity (2D vector)

#[repr(C)]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct Command {

    // This member is not documented.
    #[allow(missing_docs)]
    pub horizontal_velocity: [f64; 2],

    /// Yaw rate
    pub yaw_rate: f64,

    /// Height
    pub height: f64,

    /// Orientation (pitch, roll, yaw)
    pub pitch: f64,


    // This member is not documented.
    #[allow(missing_docs)]
    pub roll: f64,


    // This member is not documented.
    #[allow(missing_docs)]
    pub yaw: f64,

    /// Activation
    pub activation: i32,

    /// For dancing
    pub legs_location: super::super::msg::rmw::Matrix3x4,

    /// Events
    pub hop_event: bool,


    // This member is not documented.
    #[allow(missing_docs)]
    pub trot_event: bool,


    // This member is not documented.
    #[allow(missing_docs)]
    pub activate_event: bool,


    // This member is not documented.
    #[allow(missing_docs)]
    pub dance_activate_event: bool,


    // This member is not documented.
    #[allow(missing_docs)]
    pub pseudo_dance_event: bool,

}



impl Default for Command {
  fn default() -> Self {
    unsafe {
      let mut msg = std::mem::zeroed();
      if !mini_pupper_interfaces__msg__Command__init(&mut msg as *mut _) {
        panic!("Call to mini_pupper_interfaces__msg__Command__init() failed");
      }
      msg
    }
  }
}

impl rosidl_runtime_rs::SequenceAlloc for Command {
  fn sequence_init(seq: &mut rosidl_runtime_rs::Sequence<Self>, size: usize) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { mini_pupper_interfaces__msg__Command__Sequence__init(seq as *mut _, size) }
  }
  fn sequence_fini(seq: &mut rosidl_runtime_rs::Sequence<Self>) {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { mini_pupper_interfaces__msg__Command__Sequence__fini(seq as *mut _) }
  }
  fn sequence_copy(in_seq: &rosidl_runtime_rs::Sequence<Self>, out_seq: &mut rosidl_runtime_rs::Sequence<Self>) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { mini_pupper_interfaces__msg__Command__Sequence__copy(in_seq, out_seq as *mut _) }
  }
}

impl rosidl_runtime_rs::Message for Command {
  type RmwMsg = Self;
  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> { msg_cow }
  fn from_rmw_message(msg: Self::RmwMsg) -> Self { msg }
}

impl rosidl_runtime_rs::RmwMessage for Command where Self: Sized {
  const TYPE_NAME: &'static str = "mini_pupper_interfaces/msg/Command";
  fn get_type_support() -> *const std::ffi::c_void {
    // SAFETY: No preconditions for this function.
    unsafe { rosidl_typesupport_c__get_message_type_support_handle__mini_pupper_interfaces__msg__Command() }
  }
}


#[link(name = "mini_pupper_interfaces__rosidl_typesupport_c")]
extern "C" {
    fn rosidl_typesupport_c__get_message_type_support_handle__mini_pupper_interfaces__msg__LineDetectionResult() -> *const std::ffi::c_void;
}

#[link(name = "mini_pupper_interfaces__rosidl_generator_c")]
extern "C" {
    fn mini_pupper_interfaces__msg__LineDetectionResult__init(msg: *mut LineDetectionResult) -> bool;
    fn mini_pupper_interfaces__msg__LineDetectionResult__Sequence__init(seq: *mut rosidl_runtime_rs::Sequence<LineDetectionResult>, size: usize) -> bool;
    fn mini_pupper_interfaces__msg__LineDetectionResult__Sequence__fini(seq: *mut rosidl_runtime_rs::Sequence<LineDetectionResult>);
    fn mini_pupper_interfaces__msg__LineDetectionResult__Sequence__copy(in_seq: &rosidl_runtime_rs::Sequence<LineDetectionResult>, out_seq: *mut rosidl_runtime_rs::Sequence<LineDetectionResult>) -> bool;
}

// Corresponds to mini_pupper_interfaces__msg__LineDetectionResult
#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]


// This struct is not documented.
#[allow(missing_docs)]

#[repr(C)]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct LineDetectionResult {

    // This member is not documented.
    #[allow(missing_docs)]
    pub linear: rosidl_runtime_rs::String,


    // This member is not documented.
    #[allow(missing_docs)]
    pub angular: rosidl_runtime_rs::String,

}



impl Default for LineDetectionResult {
  fn default() -> Self {
    unsafe {
      let mut msg = std::mem::zeroed();
      if !mini_pupper_interfaces__msg__LineDetectionResult__init(&mut msg as *mut _) {
        panic!("Call to mini_pupper_interfaces__msg__LineDetectionResult__init() failed");
      }
      msg
    }
  }
}

impl rosidl_runtime_rs::SequenceAlloc for LineDetectionResult {
  fn sequence_init(seq: &mut rosidl_runtime_rs::Sequence<Self>, size: usize) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { mini_pupper_interfaces__msg__LineDetectionResult__Sequence__init(seq as *mut _, size) }
  }
  fn sequence_fini(seq: &mut rosidl_runtime_rs::Sequence<Self>) {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { mini_pupper_interfaces__msg__LineDetectionResult__Sequence__fini(seq as *mut _) }
  }
  fn sequence_copy(in_seq: &rosidl_runtime_rs::Sequence<Self>, out_seq: &mut rosidl_runtime_rs::Sequence<Self>) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { mini_pupper_interfaces__msg__LineDetectionResult__Sequence__copy(in_seq, out_seq as *mut _) }
  }
}

impl rosidl_runtime_rs::Message for LineDetectionResult {
  type RmwMsg = Self;
  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> { msg_cow }
  fn from_rmw_message(msg: Self::RmwMsg) -> Self { msg }
}

impl rosidl_runtime_rs::RmwMessage for LineDetectionResult where Self: Sized {
  const TYPE_NAME: &'static str = "mini_pupper_interfaces/msg/LineDetectionResult";
  fn get_type_support() -> *const std::ffi::c_void {
    // SAFETY: No preconditions for this function.
    unsafe { rosidl_typesupport_c__get_message_type_support_handle__mini_pupper_interfaces__msg__LineDetectionResult() }
  }
}


#[link(name = "mini_pupper_interfaces__rosidl_typesupport_c")]
extern "C" {
    fn rosidl_typesupport_c__get_message_type_support_handle__mini_pupper_interfaces__msg__AiLineRecognitionResult() -> *const std::ffi::c_void;
}

#[link(name = "mini_pupper_interfaces__rosidl_generator_c")]
extern "C" {
    fn mini_pupper_interfaces__msg__AiLineRecognitionResult__init(msg: *mut AiLineRecognitionResult) -> bool;
    fn mini_pupper_interfaces__msg__AiLineRecognitionResult__Sequence__init(seq: *mut rosidl_runtime_rs::Sequence<AiLineRecognitionResult>, size: usize) -> bool;
    fn mini_pupper_interfaces__msg__AiLineRecognitionResult__Sequence__fini(seq: *mut rosidl_runtime_rs::Sequence<AiLineRecognitionResult>);
    fn mini_pupper_interfaces__msg__AiLineRecognitionResult__Sequence__copy(in_seq: &rosidl_runtime_rs::Sequence<AiLineRecognitionResult>, out_seq: *mut rosidl_runtime_rs::Sequence<AiLineRecognitionResult>) -> bool;
}

// Corresponds to mini_pupper_interfaces__msg__AiLineRecognitionResult
#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]


// This struct is not documented.
#[allow(missing_docs)]

#[repr(C)]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct AiLineRecognitionResult {

    // This member is not documented.
    #[allow(missing_docs)]
    pub direction: rosidl_runtime_rs::String,


    // This member is not documented.
    #[allow(missing_docs)]
    pub extent: rosidl_runtime_rs::String,


    // This member is not documented.
    #[allow(missing_docs)]
    pub orientation: rosidl_runtime_rs::String,

}



impl Default for AiLineRecognitionResult {
  fn default() -> Self {
    unsafe {
      let mut msg = std::mem::zeroed();
      if !mini_pupper_interfaces__msg__AiLineRecognitionResult__init(&mut msg as *mut _) {
        panic!("Call to mini_pupper_interfaces__msg__AiLineRecognitionResult__init() failed");
      }
      msg
    }
  }
}

impl rosidl_runtime_rs::SequenceAlloc for AiLineRecognitionResult {
  fn sequence_init(seq: &mut rosidl_runtime_rs::Sequence<Self>, size: usize) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { mini_pupper_interfaces__msg__AiLineRecognitionResult__Sequence__init(seq as *mut _, size) }
  }
  fn sequence_fini(seq: &mut rosidl_runtime_rs::Sequence<Self>) {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { mini_pupper_interfaces__msg__AiLineRecognitionResult__Sequence__fini(seq as *mut _) }
  }
  fn sequence_copy(in_seq: &rosidl_runtime_rs::Sequence<Self>, out_seq: &mut rosidl_runtime_rs::Sequence<Self>) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { mini_pupper_interfaces__msg__AiLineRecognitionResult__Sequence__copy(in_seq, out_seq as *mut _) }
  }
}

impl rosidl_runtime_rs::Message for AiLineRecognitionResult {
  type RmwMsg = Self;
  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> { msg_cow }
  fn from_rmw_message(msg: Self::RmwMsg) -> Self { msg }
}

impl rosidl_runtime_rs::RmwMessage for AiLineRecognitionResult where Self: Sized {
  const TYPE_NAME: &'static str = "mini_pupper_interfaces/msg/AiLineRecognitionResult";
  fn get_type_support() -> *const std::ffi::c_void {
    // SAFETY: No preconditions for this function.
    unsafe { rosidl_typesupport_c__get_message_type_support_handle__mini_pupper_interfaces__msg__AiLineRecognitionResult() }
  }
}


#[link(name = "mini_pupper_interfaces__rosidl_typesupport_c")]
extern "C" {
    fn rosidl_typesupport_c__get_message_type_support_handle__mini_pupper_interfaces__msg__Tracking() -> *const std::ffi::c_void;
}

#[link(name = "mini_pupper_interfaces__rosidl_generator_c")]
extern "C" {
    fn mini_pupper_interfaces__msg__Tracking__init(msg: *mut Tracking) -> bool;
    fn mini_pupper_interfaces__msg__Tracking__Sequence__init(seq: *mut rosidl_runtime_rs::Sequence<Tracking>, size: usize) -> bool;
    fn mini_pupper_interfaces__msg__Tracking__Sequence__fini(seq: *mut rosidl_runtime_rs::Sequence<Tracking>);
    fn mini_pupper_interfaces__msg__Tracking__Sequence__copy(in_seq: &rosidl_runtime_rs::Sequence<Tracking>, out_seq: *mut rosidl_runtime_rs::Sequence<Tracking>) -> bool;
}

// Corresponds to mini_pupper_interfaces__msg__Tracking
#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]


// This struct is not documented.
#[allow(missing_docs)]

#[repr(C)]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct Tracking {

    // This member is not documented.
    #[allow(missing_docs)]
    pub confidence: f32,

    /// Normalized x-position (0=left, 1=right)
    pub center_x: f32,

    /// Normalized y-position (0=top, 1=bottom)
    pub top_y: f32,

    /// Normalized area
    pub bounding_area: f32,

    /// Unique ID for tracking (optional, -1 if not tracked)
    pub track_id: rosidl_runtime_rs::String,

}



impl Default for Tracking {
  fn default() -> Self {
    unsafe {
      let mut msg = std::mem::zeroed();
      if !mini_pupper_interfaces__msg__Tracking__init(&mut msg as *mut _) {
        panic!("Call to mini_pupper_interfaces__msg__Tracking__init() failed");
      }
      msg
    }
  }
}

impl rosidl_runtime_rs::SequenceAlloc for Tracking {
  fn sequence_init(seq: &mut rosidl_runtime_rs::Sequence<Self>, size: usize) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { mini_pupper_interfaces__msg__Tracking__Sequence__init(seq as *mut _, size) }
  }
  fn sequence_fini(seq: &mut rosidl_runtime_rs::Sequence<Self>) {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { mini_pupper_interfaces__msg__Tracking__Sequence__fini(seq as *mut _) }
  }
  fn sequence_copy(in_seq: &rosidl_runtime_rs::Sequence<Self>, out_seq: &mut rosidl_runtime_rs::Sequence<Self>) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { mini_pupper_interfaces__msg__Tracking__Sequence__copy(in_seq, out_seq as *mut _) }
  }
}

impl rosidl_runtime_rs::Message for Tracking {
  type RmwMsg = Self;
  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> { msg_cow }
  fn from_rmw_message(msg: Self::RmwMsg) -> Self { msg }
}

impl rosidl_runtime_rs::RmwMessage for Tracking where Self: Sized {
  const TYPE_NAME: &'static str = "mini_pupper_interfaces/msg/Tracking";
  fn get_type_support() -> *const std::ffi::c_void {
    // SAFETY: No preconditions for this function.
    unsafe { rosidl_typesupport_c__get_message_type_support_handle__mini_pupper_interfaces__msg__Tracking() }
  }
}


#[link(name = "mini_pupper_interfaces__rosidl_typesupport_c")]
extern "C" {
    fn rosidl_typesupport_c__get_message_type_support_handle__mini_pupper_interfaces__msg__TrackingArray() -> *const std::ffi::c_void;
}

#[link(name = "mini_pupper_interfaces__rosidl_generator_c")]
extern "C" {
    fn mini_pupper_interfaces__msg__TrackingArray__init(msg: *mut TrackingArray) -> bool;
    fn mini_pupper_interfaces__msg__TrackingArray__Sequence__init(seq: *mut rosidl_runtime_rs::Sequence<TrackingArray>, size: usize) -> bool;
    fn mini_pupper_interfaces__msg__TrackingArray__Sequence__fini(seq: *mut rosidl_runtime_rs::Sequence<TrackingArray>);
    fn mini_pupper_interfaces__msg__TrackingArray__Sequence__copy(in_seq: &rosidl_runtime_rs::Sequence<TrackingArray>, out_seq: *mut rosidl_runtime_rs::Sequence<TrackingArray>) -> bool;
}

// Corresponds to mini_pupper_interfaces__msg__TrackingArray
#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]


// This struct is not documented.
#[allow(missing_docs)]

#[repr(C)]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct TrackingArray {

    // This member is not documented.
    #[allow(missing_docs)]
    pub tracks: rosidl_runtime_rs::Sequence<super::super::msg::rmw::Tracking>,

}



impl Default for TrackingArray {
  fn default() -> Self {
    unsafe {
      let mut msg = std::mem::zeroed();
      if !mini_pupper_interfaces__msg__TrackingArray__init(&mut msg as *mut _) {
        panic!("Call to mini_pupper_interfaces__msg__TrackingArray__init() failed");
      }
      msg
    }
  }
}

impl rosidl_runtime_rs::SequenceAlloc for TrackingArray {
  fn sequence_init(seq: &mut rosidl_runtime_rs::Sequence<Self>, size: usize) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { mini_pupper_interfaces__msg__TrackingArray__Sequence__init(seq as *mut _, size) }
  }
  fn sequence_fini(seq: &mut rosidl_runtime_rs::Sequence<Self>) {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { mini_pupper_interfaces__msg__TrackingArray__Sequence__fini(seq as *mut _) }
  }
  fn sequence_copy(in_seq: &rosidl_runtime_rs::Sequence<Self>, out_seq: &mut rosidl_runtime_rs::Sequence<Self>) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { mini_pupper_interfaces__msg__TrackingArray__Sequence__copy(in_seq, out_seq as *mut _) }
  }
}

impl rosidl_runtime_rs::Message for TrackingArray {
  type RmwMsg = Self;
  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> { msg_cow }
  fn from_rmw_message(msg: Self::RmwMsg) -> Self { msg }
}

impl rosidl_runtime_rs::RmwMessage for TrackingArray where Self: Sized {
  const TYPE_NAME: &'static str = "mini_pupper_interfaces/msg/TrackingArray";
  fn get_type_support() -> *const std::ffi::c_void {
    // SAFETY: No preconditions for this function.
    unsafe { rosidl_typesupport_c__get_message_type_support_handle__mini_pupper_interfaces__msg__TrackingArray() }
  }
}


#[link(name = "mini_pupper_interfaces__rosidl_typesupport_c")]
extern "C" {
    fn rosidl_typesupport_c__get_message_type_support_handle__mini_pupper_interfaces__msg__FleetCommand() -> *const std::ffi::c_void;
}

#[link(name = "mini_pupper_interfaces__rosidl_generator_c")]
extern "C" {
    fn mini_pupper_interfaces__msg__FleetCommand__init(msg: *mut FleetCommand) -> bool;
    fn mini_pupper_interfaces__msg__FleetCommand__Sequence__init(seq: *mut rosidl_runtime_rs::Sequence<FleetCommand>, size: usize) -> bool;
    fn mini_pupper_interfaces__msg__FleetCommand__Sequence__fini(seq: *mut rosidl_runtime_rs::Sequence<FleetCommand>);
    fn mini_pupper_interfaces__msg__FleetCommand__Sequence__copy(in_seq: &rosidl_runtime_rs::Sequence<FleetCommand>, out_seq: *mut rosidl_runtime_rs::Sequence<FleetCommand>) -> bool;
}

// Corresponds to mini_pupper_interfaces__msg__FleetCommand
#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]


// This struct is not documented.
#[allow(missing_docs)]

#[repr(C)]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct FleetCommand {

    // This member is not documented.
    #[allow(missing_docs)]
    pub stamp: builtin_interfaces::msg::rmw::Time,


    // This member is not documented.
    #[allow(missing_docs)]
    pub target_heading: f64,


    // This member is not documented.
    #[allow(missing_docs)]
    pub forward_velocity: f64,


    // This member is not documented.
    #[allow(missing_docs)]
    pub angular_velocity: f64,

}



impl Default for FleetCommand {
  fn default() -> Self {
    unsafe {
      let mut msg = std::mem::zeroed();
      if !mini_pupper_interfaces__msg__FleetCommand__init(&mut msg as *mut _) {
        panic!("Call to mini_pupper_interfaces__msg__FleetCommand__init() failed");
      }
      msg
    }
  }
}

impl rosidl_runtime_rs::SequenceAlloc for FleetCommand {
  fn sequence_init(seq: &mut rosidl_runtime_rs::Sequence<Self>, size: usize) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { mini_pupper_interfaces__msg__FleetCommand__Sequence__init(seq as *mut _, size) }
  }
  fn sequence_fini(seq: &mut rosidl_runtime_rs::Sequence<Self>) {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { mini_pupper_interfaces__msg__FleetCommand__Sequence__fini(seq as *mut _) }
  }
  fn sequence_copy(in_seq: &rosidl_runtime_rs::Sequence<Self>, out_seq: &mut rosidl_runtime_rs::Sequence<Self>) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { mini_pupper_interfaces__msg__FleetCommand__Sequence__copy(in_seq, out_seq as *mut _) }
  }
}

impl rosidl_runtime_rs::Message for FleetCommand {
  type RmwMsg = Self;
  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> { msg_cow }
  fn from_rmw_message(msg: Self::RmwMsg) -> Self { msg }
}

impl rosidl_runtime_rs::RmwMessage for FleetCommand where Self: Sized {
  const TYPE_NAME: &'static str = "mini_pupper_interfaces/msg/FleetCommand";
  fn get_type_support() -> *const std::ffi::c_void {
    // SAFETY: No preconditions for this function.
    unsafe { rosidl_typesupport_c__get_message_type_support_handle__mini_pupper_interfaces__msg__FleetCommand() }
  }
}


