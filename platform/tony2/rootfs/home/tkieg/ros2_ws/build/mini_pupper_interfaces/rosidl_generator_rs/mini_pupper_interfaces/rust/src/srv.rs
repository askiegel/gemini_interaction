#[cfg(feature = "serde")]
use serde::{Deserialize, Serialize};




// Corresponds to mini_pupper_interfaces__srv__DanceCommand_Request

// This struct is not documented.
#[allow(missing_docs)]

#[allow(non_camel_case_types)]
#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct DanceCommand_Request {

    // This member is not documented.
    #[allow(missing_docs)]
    pub data: std::string::String,

}



impl Default for DanceCommand_Request {
  fn default() -> Self {
    <Self as rosidl_runtime_rs::Message>::from_rmw_message(super::srv::rmw::DanceCommand_Request::default())
  }
}

impl rosidl_runtime_rs::Message for DanceCommand_Request {
  type RmwMsg = super::srv::rmw::DanceCommand_Request;

  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> {
    match msg_cow {
      std::borrow::Cow::Owned(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
        data: msg.data.as_str().into(),
      }),
      std::borrow::Cow::Borrowed(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
        data: msg.data.as_str().into(),
      })
    }
  }

  fn from_rmw_message(msg: Self::RmwMsg) -> Self {
    Self {
      data: msg.data.to_string(),
    }
  }
}


// Corresponds to mini_pupper_interfaces__srv__DanceCommand_Response

// This struct is not documented.
#[allow(missing_docs)]

#[allow(non_camel_case_types)]
#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct DanceCommand_Response {

    // This member is not documented.
    #[allow(missing_docs)]
    pub executed: bool,

}



impl Default for DanceCommand_Response {
  fn default() -> Self {
    <Self as rosidl_runtime_rs::Message>::from_rmw_message(super::srv::rmw::DanceCommand_Response::default())
  }
}

impl rosidl_runtime_rs::Message for DanceCommand_Response {
  type RmwMsg = super::srv::rmw::DanceCommand_Response;

  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> {
    match msg_cow {
      std::borrow::Cow::Owned(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
        executed: msg.executed,
      }),
      std::borrow::Cow::Borrowed(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
      executed: msg.executed,
      })
    }
  }

  fn from_rmw_message(msg: Self::RmwMsg) -> Self {
    Self {
      executed: msg.executed,
    }
  }
}


// Corresponds to mini_pupper_interfaces__srv__PlayMusic_Request

// This struct is not documented.
#[allow(missing_docs)]

#[allow(non_camel_case_types)]
#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct PlayMusic_Request {
    /// The name of the song file
    pub file_name: std::string::String,

    /// Optional offset (in seconds) to start loading the audio file
    pub start_second: f32,

    /// Optional duration to be played
    pub duration: f32,

}



impl Default for PlayMusic_Request {
  fn default() -> Self {
    <Self as rosidl_runtime_rs::Message>::from_rmw_message(super::srv::rmw::PlayMusic_Request::default())
  }
}

impl rosidl_runtime_rs::Message for PlayMusic_Request {
  type RmwMsg = super::srv::rmw::PlayMusic_Request;

  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> {
    match msg_cow {
      std::borrow::Cow::Owned(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
        file_name: msg.file_name.as_str().into(),
        start_second: msg.start_second,
        duration: msg.duration,
      }),
      std::borrow::Cow::Borrowed(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
        file_name: msg.file_name.as_str().into(),
      start_second: msg.start_second,
      duration: msg.duration,
      })
    }
  }

  fn from_rmw_message(msg: Self::RmwMsg) -> Self {
    Self {
      file_name: msg.file_name.to_string(),
      start_second: msg.start_second,
      duration: msg.duration,
    }
  }
}


// Corresponds to mini_pupper_interfaces__srv__PlayMusic_Response

// This struct is not documented.
#[allow(missing_docs)]

#[allow(non_camel_case_types)]
#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct PlayMusic_Response {
    /// Indicates whether the command was executed successfully
    pub success: bool,

    /// Additional information or error message
    pub message: std::string::String,

}



impl Default for PlayMusic_Response {
  fn default() -> Self {
    <Self as rosidl_runtime_rs::Message>::from_rmw_message(super::srv::rmw::PlayMusic_Response::default())
  }
}

impl rosidl_runtime_rs::Message for PlayMusic_Response {
  type RmwMsg = super::srv::rmw::PlayMusic_Response;

  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> {
    match msg_cow {
      std::borrow::Cow::Owned(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
        success: msg.success,
        message: msg.message.as_str().into(),
      }),
      std::borrow::Cow::Borrowed(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
      success: msg.success,
        message: msg.message.as_str().into(),
      })
    }
  }

  fn from_rmw_message(msg: Self::RmwMsg) -> Self {
    Self {
      success: msg.success,
      message: msg.message.to_string(),
    }
  }
}


// Corresponds to mini_pupper_interfaces__srv__StopMusic_Request

// This struct is not documented.
#[allow(missing_docs)]

#[allow(non_camel_case_types)]
#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct StopMusic_Request {

    // This member is not documented.
    #[allow(missing_docs)]
    pub structure_needs_at_least_one_member: u8,

}



impl Default for StopMusic_Request {
  fn default() -> Self {
    <Self as rosidl_runtime_rs::Message>::from_rmw_message(super::srv::rmw::StopMusic_Request::default())
  }
}

impl rosidl_runtime_rs::Message for StopMusic_Request {
  type RmwMsg = super::srv::rmw::StopMusic_Request;

  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> {
    match msg_cow {
      std::borrow::Cow::Owned(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
        structure_needs_at_least_one_member: msg.structure_needs_at_least_one_member,
      }),
      std::borrow::Cow::Borrowed(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
      structure_needs_at_least_one_member: msg.structure_needs_at_least_one_member,
      })
    }
  }

  fn from_rmw_message(msg: Self::RmwMsg) -> Self {
    Self {
      structure_needs_at_least_one_member: msg.structure_needs_at_least_one_member,
    }
  }
}


// Corresponds to mini_pupper_interfaces__srv__StopMusic_Response

// This struct is not documented.
#[allow(missing_docs)]

#[allow(non_camel_case_types)]
#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct StopMusic_Response {
    /// Indicates whether the command was executed successfully
    pub success: bool,

    /// Additional information or error message
    pub message: std::string::String,

}



impl Default for StopMusic_Response {
  fn default() -> Self {
    <Self as rosidl_runtime_rs::Message>::from_rmw_message(super::srv::rmw::StopMusic_Response::default())
  }
}

impl rosidl_runtime_rs::Message for StopMusic_Response {
  type RmwMsg = super::srv::rmw::StopMusic_Response;

  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> {
    match msg_cow {
      std::borrow::Cow::Owned(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
        success: msg.success,
        message: msg.message.as_str().into(),
      }),
      std::borrow::Cow::Borrowed(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
      success: msg.success,
        message: msg.message.as_str().into(),
      })
    }
  }

  fn from_rmw_message(msg: Self::RmwMsg) -> Self {
    Self {
      success: msg.success,
      message: msg.message.to_string(),
    }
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


