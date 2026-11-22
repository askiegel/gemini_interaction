#[cfg(feature = "serde")]
use serde::{Deserialize, Serialize};



#[link(name = "mini_pupper_interfaces__rosidl_typesupport_c")]
extern "C" {
    fn rosidl_typesupport_c__get_message_type_support_handle__mini_pupper_interfaces__srv__DanceCommand_Request() -> *const std::ffi::c_void;
}

#[link(name = "mini_pupper_interfaces__rosidl_generator_c")]
extern "C" {
    fn mini_pupper_interfaces__srv__DanceCommand_Request__init(msg: *mut DanceCommand_Request) -> bool;
    fn mini_pupper_interfaces__srv__DanceCommand_Request__Sequence__init(seq: *mut rosidl_runtime_rs::Sequence<DanceCommand_Request>, size: usize) -> bool;
    fn mini_pupper_interfaces__srv__DanceCommand_Request__Sequence__fini(seq: *mut rosidl_runtime_rs::Sequence<DanceCommand_Request>);
    fn mini_pupper_interfaces__srv__DanceCommand_Request__Sequence__copy(in_seq: &rosidl_runtime_rs::Sequence<DanceCommand_Request>, out_seq: *mut rosidl_runtime_rs::Sequence<DanceCommand_Request>) -> bool;
}

// Corresponds to mini_pupper_interfaces__srv__DanceCommand_Request
#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]


// This struct is not documented.
#[allow(missing_docs)]

#[allow(non_camel_case_types)]
#[repr(C)]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct DanceCommand_Request {

    // This member is not documented.
    #[allow(missing_docs)]
    pub data: rosidl_runtime_rs::String,

}



impl Default for DanceCommand_Request {
  fn default() -> Self {
    unsafe {
      let mut msg = std::mem::zeroed();
      if !mini_pupper_interfaces__srv__DanceCommand_Request__init(&mut msg as *mut _) {
        panic!("Call to mini_pupper_interfaces__srv__DanceCommand_Request__init() failed");
      }
      msg
    }
  }
}

impl rosidl_runtime_rs::SequenceAlloc for DanceCommand_Request {
  fn sequence_init(seq: &mut rosidl_runtime_rs::Sequence<Self>, size: usize) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { mini_pupper_interfaces__srv__DanceCommand_Request__Sequence__init(seq as *mut _, size) }
  }
  fn sequence_fini(seq: &mut rosidl_runtime_rs::Sequence<Self>) {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { mini_pupper_interfaces__srv__DanceCommand_Request__Sequence__fini(seq as *mut _) }
  }
  fn sequence_copy(in_seq: &rosidl_runtime_rs::Sequence<Self>, out_seq: &mut rosidl_runtime_rs::Sequence<Self>) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { mini_pupper_interfaces__srv__DanceCommand_Request__Sequence__copy(in_seq, out_seq as *mut _) }
  }
}

impl rosidl_runtime_rs::Message for DanceCommand_Request {
  type RmwMsg = Self;
  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> { msg_cow }
  fn from_rmw_message(msg: Self::RmwMsg) -> Self { msg }
}

impl rosidl_runtime_rs::RmwMessage for DanceCommand_Request where Self: Sized {
  const TYPE_NAME: &'static str = "mini_pupper_interfaces/srv/DanceCommand_Request";
  fn get_type_support() -> *const std::ffi::c_void {
    // SAFETY: No preconditions for this function.
    unsafe { rosidl_typesupport_c__get_message_type_support_handle__mini_pupper_interfaces__srv__DanceCommand_Request() }
  }
}


#[link(name = "mini_pupper_interfaces__rosidl_typesupport_c")]
extern "C" {
    fn rosidl_typesupport_c__get_message_type_support_handle__mini_pupper_interfaces__srv__DanceCommand_Response() -> *const std::ffi::c_void;
}

#[link(name = "mini_pupper_interfaces__rosidl_generator_c")]
extern "C" {
    fn mini_pupper_interfaces__srv__DanceCommand_Response__init(msg: *mut DanceCommand_Response) -> bool;
    fn mini_pupper_interfaces__srv__DanceCommand_Response__Sequence__init(seq: *mut rosidl_runtime_rs::Sequence<DanceCommand_Response>, size: usize) -> bool;
    fn mini_pupper_interfaces__srv__DanceCommand_Response__Sequence__fini(seq: *mut rosidl_runtime_rs::Sequence<DanceCommand_Response>);
    fn mini_pupper_interfaces__srv__DanceCommand_Response__Sequence__copy(in_seq: &rosidl_runtime_rs::Sequence<DanceCommand_Response>, out_seq: *mut rosidl_runtime_rs::Sequence<DanceCommand_Response>) -> bool;
}

// Corresponds to mini_pupper_interfaces__srv__DanceCommand_Response
#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]


// This struct is not documented.
#[allow(missing_docs)]

#[allow(non_camel_case_types)]
#[repr(C)]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct DanceCommand_Response {

    // This member is not documented.
    #[allow(missing_docs)]
    pub executed: bool,

}



impl Default for DanceCommand_Response {
  fn default() -> Self {
    unsafe {
      let mut msg = std::mem::zeroed();
      if !mini_pupper_interfaces__srv__DanceCommand_Response__init(&mut msg as *mut _) {
        panic!("Call to mini_pupper_interfaces__srv__DanceCommand_Response__init() failed");
      }
      msg
    }
  }
}

impl rosidl_runtime_rs::SequenceAlloc for DanceCommand_Response {
  fn sequence_init(seq: &mut rosidl_runtime_rs::Sequence<Self>, size: usize) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { mini_pupper_interfaces__srv__DanceCommand_Response__Sequence__init(seq as *mut _, size) }
  }
  fn sequence_fini(seq: &mut rosidl_runtime_rs::Sequence<Self>) {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { mini_pupper_interfaces__srv__DanceCommand_Response__Sequence__fini(seq as *mut _) }
  }
  fn sequence_copy(in_seq: &rosidl_runtime_rs::Sequence<Self>, out_seq: &mut rosidl_runtime_rs::Sequence<Self>) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { mini_pupper_interfaces__srv__DanceCommand_Response__Sequence__copy(in_seq, out_seq as *mut _) }
  }
}

impl rosidl_runtime_rs::Message for DanceCommand_Response {
  type RmwMsg = Self;
  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> { msg_cow }
  fn from_rmw_message(msg: Self::RmwMsg) -> Self { msg }
}

impl rosidl_runtime_rs::RmwMessage for DanceCommand_Response where Self: Sized {
  const TYPE_NAME: &'static str = "mini_pupper_interfaces/srv/DanceCommand_Response";
  fn get_type_support() -> *const std::ffi::c_void {
    // SAFETY: No preconditions for this function.
    unsafe { rosidl_typesupport_c__get_message_type_support_handle__mini_pupper_interfaces__srv__DanceCommand_Response() }
  }
}


#[link(name = "mini_pupper_interfaces__rosidl_typesupport_c")]
extern "C" {
    fn rosidl_typesupport_c__get_message_type_support_handle__mini_pupper_interfaces__srv__PlayMusic_Request() -> *const std::ffi::c_void;
}

#[link(name = "mini_pupper_interfaces__rosidl_generator_c")]
extern "C" {
    fn mini_pupper_interfaces__srv__PlayMusic_Request__init(msg: *mut PlayMusic_Request) -> bool;
    fn mini_pupper_interfaces__srv__PlayMusic_Request__Sequence__init(seq: *mut rosidl_runtime_rs::Sequence<PlayMusic_Request>, size: usize) -> bool;
    fn mini_pupper_interfaces__srv__PlayMusic_Request__Sequence__fini(seq: *mut rosidl_runtime_rs::Sequence<PlayMusic_Request>);
    fn mini_pupper_interfaces__srv__PlayMusic_Request__Sequence__copy(in_seq: &rosidl_runtime_rs::Sequence<PlayMusic_Request>, out_seq: *mut rosidl_runtime_rs::Sequence<PlayMusic_Request>) -> bool;
}

// Corresponds to mini_pupper_interfaces__srv__PlayMusic_Request
#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]


// This struct is not documented.
#[allow(missing_docs)]

#[allow(non_camel_case_types)]
#[repr(C)]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct PlayMusic_Request {
    /// The name of the song file
    pub file_name: rosidl_runtime_rs::String,

    /// Optional offset (in seconds) to start loading the audio file
    pub start_second: f32,

    /// Optional duration to be played
    pub duration: f32,

}



impl Default for PlayMusic_Request {
  fn default() -> Self {
    unsafe {
      let mut msg = std::mem::zeroed();
      if !mini_pupper_interfaces__srv__PlayMusic_Request__init(&mut msg as *mut _) {
        panic!("Call to mini_pupper_interfaces__srv__PlayMusic_Request__init() failed");
      }
      msg
    }
  }
}

impl rosidl_runtime_rs::SequenceAlloc for PlayMusic_Request {
  fn sequence_init(seq: &mut rosidl_runtime_rs::Sequence<Self>, size: usize) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { mini_pupper_interfaces__srv__PlayMusic_Request__Sequence__init(seq as *mut _, size) }
  }
  fn sequence_fini(seq: &mut rosidl_runtime_rs::Sequence<Self>) {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { mini_pupper_interfaces__srv__PlayMusic_Request__Sequence__fini(seq as *mut _) }
  }
  fn sequence_copy(in_seq: &rosidl_runtime_rs::Sequence<Self>, out_seq: &mut rosidl_runtime_rs::Sequence<Self>) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { mini_pupper_interfaces__srv__PlayMusic_Request__Sequence__copy(in_seq, out_seq as *mut _) }
  }
}

impl rosidl_runtime_rs::Message for PlayMusic_Request {
  type RmwMsg = Self;
  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> { msg_cow }
  fn from_rmw_message(msg: Self::RmwMsg) -> Self { msg }
}

impl rosidl_runtime_rs::RmwMessage for PlayMusic_Request where Self: Sized {
  const TYPE_NAME: &'static str = "mini_pupper_interfaces/srv/PlayMusic_Request";
  fn get_type_support() -> *const std::ffi::c_void {
    // SAFETY: No preconditions for this function.
    unsafe { rosidl_typesupport_c__get_message_type_support_handle__mini_pupper_interfaces__srv__PlayMusic_Request() }
  }
}


#[link(name = "mini_pupper_interfaces__rosidl_typesupport_c")]
extern "C" {
    fn rosidl_typesupport_c__get_message_type_support_handle__mini_pupper_interfaces__srv__PlayMusic_Response() -> *const std::ffi::c_void;
}

#[link(name = "mini_pupper_interfaces__rosidl_generator_c")]
extern "C" {
    fn mini_pupper_interfaces__srv__PlayMusic_Response__init(msg: *mut PlayMusic_Response) -> bool;
    fn mini_pupper_interfaces__srv__PlayMusic_Response__Sequence__init(seq: *mut rosidl_runtime_rs::Sequence<PlayMusic_Response>, size: usize) -> bool;
    fn mini_pupper_interfaces__srv__PlayMusic_Response__Sequence__fini(seq: *mut rosidl_runtime_rs::Sequence<PlayMusic_Response>);
    fn mini_pupper_interfaces__srv__PlayMusic_Response__Sequence__copy(in_seq: &rosidl_runtime_rs::Sequence<PlayMusic_Response>, out_seq: *mut rosidl_runtime_rs::Sequence<PlayMusic_Response>) -> bool;
}

// Corresponds to mini_pupper_interfaces__srv__PlayMusic_Response
#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]


// This struct is not documented.
#[allow(missing_docs)]

#[allow(non_camel_case_types)]
#[repr(C)]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct PlayMusic_Response {
    /// Indicates whether the command was executed successfully
    pub success: bool,

    /// Additional information or error message
    pub message: rosidl_runtime_rs::String,

}



impl Default for PlayMusic_Response {
  fn default() -> Self {
    unsafe {
      let mut msg = std::mem::zeroed();
      if !mini_pupper_interfaces__srv__PlayMusic_Response__init(&mut msg as *mut _) {
        panic!("Call to mini_pupper_interfaces__srv__PlayMusic_Response__init() failed");
      }
      msg
    }
  }
}

impl rosidl_runtime_rs::SequenceAlloc for PlayMusic_Response {
  fn sequence_init(seq: &mut rosidl_runtime_rs::Sequence<Self>, size: usize) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { mini_pupper_interfaces__srv__PlayMusic_Response__Sequence__init(seq as *mut _, size) }
  }
  fn sequence_fini(seq: &mut rosidl_runtime_rs::Sequence<Self>) {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { mini_pupper_interfaces__srv__PlayMusic_Response__Sequence__fini(seq as *mut _) }
  }
  fn sequence_copy(in_seq: &rosidl_runtime_rs::Sequence<Self>, out_seq: &mut rosidl_runtime_rs::Sequence<Self>) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { mini_pupper_interfaces__srv__PlayMusic_Response__Sequence__copy(in_seq, out_seq as *mut _) }
  }
}

impl rosidl_runtime_rs::Message for PlayMusic_Response {
  type RmwMsg = Self;
  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> { msg_cow }
  fn from_rmw_message(msg: Self::RmwMsg) -> Self { msg }
}

impl rosidl_runtime_rs::RmwMessage for PlayMusic_Response where Self: Sized {
  const TYPE_NAME: &'static str = "mini_pupper_interfaces/srv/PlayMusic_Response";
  fn get_type_support() -> *const std::ffi::c_void {
    // SAFETY: No preconditions for this function.
    unsafe { rosidl_typesupport_c__get_message_type_support_handle__mini_pupper_interfaces__srv__PlayMusic_Response() }
  }
}


#[link(name = "mini_pupper_interfaces__rosidl_typesupport_c")]
extern "C" {
    fn rosidl_typesupport_c__get_message_type_support_handle__mini_pupper_interfaces__srv__StopMusic_Request() -> *const std::ffi::c_void;
}

#[link(name = "mini_pupper_interfaces__rosidl_generator_c")]
extern "C" {
    fn mini_pupper_interfaces__srv__StopMusic_Request__init(msg: *mut StopMusic_Request) -> bool;
    fn mini_pupper_interfaces__srv__StopMusic_Request__Sequence__init(seq: *mut rosidl_runtime_rs::Sequence<StopMusic_Request>, size: usize) -> bool;
    fn mini_pupper_interfaces__srv__StopMusic_Request__Sequence__fini(seq: *mut rosidl_runtime_rs::Sequence<StopMusic_Request>);
    fn mini_pupper_interfaces__srv__StopMusic_Request__Sequence__copy(in_seq: &rosidl_runtime_rs::Sequence<StopMusic_Request>, out_seq: *mut rosidl_runtime_rs::Sequence<StopMusic_Request>) -> bool;
}

// Corresponds to mini_pupper_interfaces__srv__StopMusic_Request
#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]


// This struct is not documented.
#[allow(missing_docs)]

#[allow(non_camel_case_types)]
#[repr(C)]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct StopMusic_Request {

    // This member is not documented.
    #[allow(missing_docs)]
    pub structure_needs_at_least_one_member: u8,

}



impl Default for StopMusic_Request {
  fn default() -> Self {
    unsafe {
      let mut msg = std::mem::zeroed();
      if !mini_pupper_interfaces__srv__StopMusic_Request__init(&mut msg as *mut _) {
        panic!("Call to mini_pupper_interfaces__srv__StopMusic_Request__init() failed");
      }
      msg
    }
  }
}

impl rosidl_runtime_rs::SequenceAlloc for StopMusic_Request {
  fn sequence_init(seq: &mut rosidl_runtime_rs::Sequence<Self>, size: usize) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { mini_pupper_interfaces__srv__StopMusic_Request__Sequence__init(seq as *mut _, size) }
  }
  fn sequence_fini(seq: &mut rosidl_runtime_rs::Sequence<Self>) {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { mini_pupper_interfaces__srv__StopMusic_Request__Sequence__fini(seq as *mut _) }
  }
  fn sequence_copy(in_seq: &rosidl_runtime_rs::Sequence<Self>, out_seq: &mut rosidl_runtime_rs::Sequence<Self>) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { mini_pupper_interfaces__srv__StopMusic_Request__Sequence__copy(in_seq, out_seq as *mut _) }
  }
}

impl rosidl_runtime_rs::Message for StopMusic_Request {
  type RmwMsg = Self;
  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> { msg_cow }
  fn from_rmw_message(msg: Self::RmwMsg) -> Self { msg }
}

impl rosidl_runtime_rs::RmwMessage for StopMusic_Request where Self: Sized {
  const TYPE_NAME: &'static str = "mini_pupper_interfaces/srv/StopMusic_Request";
  fn get_type_support() -> *const std::ffi::c_void {
    // SAFETY: No preconditions for this function.
    unsafe { rosidl_typesupport_c__get_message_type_support_handle__mini_pupper_interfaces__srv__StopMusic_Request() }
  }
}


#[link(name = "mini_pupper_interfaces__rosidl_typesupport_c")]
extern "C" {
    fn rosidl_typesupport_c__get_message_type_support_handle__mini_pupper_interfaces__srv__StopMusic_Response() -> *const std::ffi::c_void;
}

#[link(name = "mini_pupper_interfaces__rosidl_generator_c")]
extern "C" {
    fn mini_pupper_interfaces__srv__StopMusic_Response__init(msg: *mut StopMusic_Response) -> bool;
    fn mini_pupper_interfaces__srv__StopMusic_Response__Sequence__init(seq: *mut rosidl_runtime_rs::Sequence<StopMusic_Response>, size: usize) -> bool;
    fn mini_pupper_interfaces__srv__StopMusic_Response__Sequence__fini(seq: *mut rosidl_runtime_rs::Sequence<StopMusic_Response>);
    fn mini_pupper_interfaces__srv__StopMusic_Response__Sequence__copy(in_seq: &rosidl_runtime_rs::Sequence<StopMusic_Response>, out_seq: *mut rosidl_runtime_rs::Sequence<StopMusic_Response>) -> bool;
}

// Corresponds to mini_pupper_interfaces__srv__StopMusic_Response
#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]


// This struct is not documented.
#[allow(missing_docs)]

#[allow(non_camel_case_types)]
#[repr(C)]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct StopMusic_Response {
    /// Indicates whether the command was executed successfully
    pub success: bool,

    /// Additional information or error message
    pub message: rosidl_runtime_rs::String,

}



impl Default for StopMusic_Response {
  fn default() -> Self {
    unsafe {
      let mut msg = std::mem::zeroed();
      if !mini_pupper_interfaces__srv__StopMusic_Response__init(&mut msg as *mut _) {
        panic!("Call to mini_pupper_interfaces__srv__StopMusic_Response__init() failed");
      }
      msg
    }
  }
}

impl rosidl_runtime_rs::SequenceAlloc for StopMusic_Response {
  fn sequence_init(seq: &mut rosidl_runtime_rs::Sequence<Self>, size: usize) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { mini_pupper_interfaces__srv__StopMusic_Response__Sequence__init(seq as *mut _, size) }
  }
  fn sequence_fini(seq: &mut rosidl_runtime_rs::Sequence<Self>) {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { mini_pupper_interfaces__srv__StopMusic_Response__Sequence__fini(seq as *mut _) }
  }
  fn sequence_copy(in_seq: &rosidl_runtime_rs::Sequence<Self>, out_seq: &mut rosidl_runtime_rs::Sequence<Self>) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { mini_pupper_interfaces__srv__StopMusic_Response__Sequence__copy(in_seq, out_seq as *mut _) }
  }
}

impl rosidl_runtime_rs::Message for StopMusic_Response {
  type RmwMsg = Self;
  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> { msg_cow }
  fn from_rmw_message(msg: Self::RmwMsg) -> Self { msg }
}

impl rosidl_runtime_rs::RmwMessage for StopMusic_Response where Self: Sized {
  const TYPE_NAME: &'static str = "mini_pupper_interfaces/srv/StopMusic_Response";
  fn get_type_support() -> *const std::ffi::c_void {
    // SAFETY: No preconditions for this function.
    unsafe { rosidl_typesupport_c__get_message_type_support_handle__mini_pupper_interfaces__srv__StopMusic_Response() }
  }
}






#[link(name = "mini_pupper_interfaces__rosidl_typesupport_c")]
extern "C" {
    fn rosidl_typesupport_c__get_service_type_support_handle__mini_pupper_interfaces__srv__DanceCommand() -> *const std::ffi::c_void;
}

// Corresponds to mini_pupper_interfaces__srv__DanceCommand
#[allow(missing_docs, non_camel_case_types)]
pub struct DanceCommand;

impl rosidl_runtime_rs::Service for DanceCommand {
    type Request = DanceCommand_Request;
    type Response = DanceCommand_Response;

    fn get_type_support() -> *const std::ffi::c_void {
        // SAFETY: No preconditions for this function.
        unsafe { rosidl_typesupport_c__get_service_type_support_handle__mini_pupper_interfaces__srv__DanceCommand() }
    }
}




#[link(name = "mini_pupper_interfaces__rosidl_typesupport_c")]
extern "C" {
    fn rosidl_typesupport_c__get_service_type_support_handle__mini_pupper_interfaces__srv__PlayMusic() -> *const std::ffi::c_void;
}

// Corresponds to mini_pupper_interfaces__srv__PlayMusic
#[allow(missing_docs, non_camel_case_types)]
pub struct PlayMusic;

impl rosidl_runtime_rs::Service for PlayMusic {
    type Request = PlayMusic_Request;
    type Response = PlayMusic_Response;

    fn get_type_support() -> *const std::ffi::c_void {
        // SAFETY: No preconditions for this function.
        unsafe { rosidl_typesupport_c__get_service_type_support_handle__mini_pupper_interfaces__srv__PlayMusic() }
    }
}




#[link(name = "mini_pupper_interfaces__rosidl_typesupport_c")]
extern "C" {
    fn rosidl_typesupport_c__get_service_type_support_handle__mini_pupper_interfaces__srv__StopMusic() -> *const std::ffi::c_void;
}

// Corresponds to mini_pupper_interfaces__srv__StopMusic
#[allow(missing_docs, non_camel_case_types)]
pub struct StopMusic;

impl rosidl_runtime_rs::Service for StopMusic {
    type Request = StopMusic_Request;
    type Response = StopMusic_Response;

    fn get_type_support() -> *const std::ffi::c_void {
        // SAFETY: No preconditions for this function.
        unsafe { rosidl_typesupport_c__get_service_type_support_handle__mini_pupper_interfaces__srv__StopMusic() }
    }
}


