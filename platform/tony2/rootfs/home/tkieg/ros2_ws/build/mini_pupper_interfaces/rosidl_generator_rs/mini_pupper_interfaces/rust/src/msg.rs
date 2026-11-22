#[cfg(feature = "serde")]
use serde::{Deserialize, Serialize};



// Corresponds to mini_pupper_interfaces__msg__Matrix3x4

// This struct is not documented.
#[allow(missing_docs)]

#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]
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
    <Self as rosidl_runtime_rs::Message>::from_rmw_message(super::msg::rmw::Matrix3x4::default())
  }
}

impl rosidl_runtime_rs::Message for Matrix3x4 {
  type RmwMsg = super::msg::rmw::Matrix3x4;

  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> {
    match msg_cow {
      std::borrow::Cow::Owned(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
        row1: msg.row1,
        row2: msg.row2,
        row3: msg.row3,
      }),
      std::borrow::Cow::Borrowed(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
        row1: msg.row1,
        row2: msg.row2,
        row3: msg.row3,
      })
    }
  }

  fn from_rmw_message(msg: Self::RmwMsg) -> Self {
    Self {
      row1: msg.row1,
      row2: msg.row2,
      row3: msg.row3,
    }
  }
}


// Corresponds to mini_pupper_interfaces__msg__Command
/// Horizontal velocity (2D vector)

#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]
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
    pub legs_location: super::msg::Matrix3x4,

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
    <Self as rosidl_runtime_rs::Message>::from_rmw_message(super::msg::rmw::Command::default())
  }
}

impl rosidl_runtime_rs::Message for Command {
  type RmwMsg = super::msg::rmw::Command;

  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> {
    match msg_cow {
      std::borrow::Cow::Owned(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
        horizontal_velocity: msg.horizontal_velocity,
        yaw_rate: msg.yaw_rate,
        height: msg.height,
        pitch: msg.pitch,
        roll: msg.roll,
        yaw: msg.yaw,
        activation: msg.activation,
        legs_location: super::msg::Matrix3x4::into_rmw_message(std::borrow::Cow::Owned(msg.legs_location)).into_owned(),
        hop_event: msg.hop_event,
        trot_event: msg.trot_event,
        activate_event: msg.activate_event,
        dance_activate_event: msg.dance_activate_event,
        pseudo_dance_event: msg.pseudo_dance_event,
      }),
      std::borrow::Cow::Borrowed(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
        horizontal_velocity: msg.horizontal_velocity,
      yaw_rate: msg.yaw_rate,
      height: msg.height,
      pitch: msg.pitch,
      roll: msg.roll,
      yaw: msg.yaw,
      activation: msg.activation,
        legs_location: super::msg::Matrix3x4::into_rmw_message(std::borrow::Cow::Borrowed(&msg.legs_location)).into_owned(),
      hop_event: msg.hop_event,
      trot_event: msg.trot_event,
      activate_event: msg.activate_event,
      dance_activate_event: msg.dance_activate_event,
      pseudo_dance_event: msg.pseudo_dance_event,
      })
    }
  }

  fn from_rmw_message(msg: Self::RmwMsg) -> Self {
    Self {
      horizontal_velocity: msg.horizontal_velocity,
      yaw_rate: msg.yaw_rate,
      height: msg.height,
      pitch: msg.pitch,
      roll: msg.roll,
      yaw: msg.yaw,
      activation: msg.activation,
      legs_location: super::msg::Matrix3x4::from_rmw_message(msg.legs_location),
      hop_event: msg.hop_event,
      trot_event: msg.trot_event,
      activate_event: msg.activate_event,
      dance_activate_event: msg.dance_activate_event,
      pseudo_dance_event: msg.pseudo_dance_event,
    }
  }
}


// Corresponds to mini_pupper_interfaces__msg__LineDetectionResult

// This struct is not documented.
#[allow(missing_docs)]

#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct LineDetectionResult {

    // This member is not documented.
    #[allow(missing_docs)]
    pub linear: std::string::String,


    // This member is not documented.
    #[allow(missing_docs)]
    pub angular: std::string::String,

}



impl Default for LineDetectionResult {
  fn default() -> Self {
    <Self as rosidl_runtime_rs::Message>::from_rmw_message(super::msg::rmw::LineDetectionResult::default())
  }
}

impl rosidl_runtime_rs::Message for LineDetectionResult {
  type RmwMsg = super::msg::rmw::LineDetectionResult;

  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> {
    match msg_cow {
      std::borrow::Cow::Owned(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
        linear: msg.linear.as_str().into(),
        angular: msg.angular.as_str().into(),
      }),
      std::borrow::Cow::Borrowed(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
        linear: msg.linear.as_str().into(),
        angular: msg.angular.as_str().into(),
      })
    }
  }

  fn from_rmw_message(msg: Self::RmwMsg) -> Self {
    Self {
      linear: msg.linear.to_string(),
      angular: msg.angular.to_string(),
    }
  }
}


// Corresponds to mini_pupper_interfaces__msg__AiLineRecognitionResult

// This struct is not documented.
#[allow(missing_docs)]

#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct AiLineRecognitionResult {

    // This member is not documented.
    #[allow(missing_docs)]
    pub direction: std::string::String,


    // This member is not documented.
    #[allow(missing_docs)]
    pub extent: std::string::String,


    // This member is not documented.
    #[allow(missing_docs)]
    pub orientation: std::string::String,

}



impl Default for AiLineRecognitionResult {
  fn default() -> Self {
    <Self as rosidl_runtime_rs::Message>::from_rmw_message(super::msg::rmw::AiLineRecognitionResult::default())
  }
}

impl rosidl_runtime_rs::Message for AiLineRecognitionResult {
  type RmwMsg = super::msg::rmw::AiLineRecognitionResult;

  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> {
    match msg_cow {
      std::borrow::Cow::Owned(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
        direction: msg.direction.as_str().into(),
        extent: msg.extent.as_str().into(),
        orientation: msg.orientation.as_str().into(),
      }),
      std::borrow::Cow::Borrowed(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
        direction: msg.direction.as_str().into(),
        extent: msg.extent.as_str().into(),
        orientation: msg.orientation.as_str().into(),
      })
    }
  }

  fn from_rmw_message(msg: Self::RmwMsg) -> Self {
    Self {
      direction: msg.direction.to_string(),
      extent: msg.extent.to_string(),
      orientation: msg.orientation.to_string(),
    }
  }
}


// Corresponds to mini_pupper_interfaces__msg__Tracking

// This struct is not documented.
#[allow(missing_docs)]

#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]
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
    pub track_id: std::string::String,

}



impl Default for Tracking {
  fn default() -> Self {
    <Self as rosidl_runtime_rs::Message>::from_rmw_message(super::msg::rmw::Tracking::default())
  }
}

impl rosidl_runtime_rs::Message for Tracking {
  type RmwMsg = super::msg::rmw::Tracking;

  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> {
    match msg_cow {
      std::borrow::Cow::Owned(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
        confidence: msg.confidence,
        center_x: msg.center_x,
        top_y: msg.top_y,
        bounding_area: msg.bounding_area,
        track_id: msg.track_id.as_str().into(),
      }),
      std::borrow::Cow::Borrowed(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
      confidence: msg.confidence,
      center_x: msg.center_x,
      top_y: msg.top_y,
      bounding_area: msg.bounding_area,
        track_id: msg.track_id.as_str().into(),
      })
    }
  }

  fn from_rmw_message(msg: Self::RmwMsg) -> Self {
    Self {
      confidence: msg.confidence,
      center_x: msg.center_x,
      top_y: msg.top_y,
      bounding_area: msg.bounding_area,
      track_id: msg.track_id.to_string(),
    }
  }
}


// Corresponds to mini_pupper_interfaces__msg__TrackingArray

// This struct is not documented.
#[allow(missing_docs)]

#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct TrackingArray {

    // This member is not documented.
    #[allow(missing_docs)]
    pub tracks: Vec<super::msg::Tracking>,

}



impl Default for TrackingArray {
  fn default() -> Self {
    <Self as rosidl_runtime_rs::Message>::from_rmw_message(super::msg::rmw::TrackingArray::default())
  }
}

impl rosidl_runtime_rs::Message for TrackingArray {
  type RmwMsg = super::msg::rmw::TrackingArray;

  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> {
    match msg_cow {
      std::borrow::Cow::Owned(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
        tracks: msg.tracks
          .into_iter()
          .map(|elem| super::msg::Tracking::into_rmw_message(std::borrow::Cow::Owned(elem)).into_owned())
          .collect(),
      }),
      std::borrow::Cow::Borrowed(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
        tracks: msg.tracks
          .iter()
          .map(|elem| super::msg::Tracking::into_rmw_message(std::borrow::Cow::Borrowed(elem)).into_owned())
          .collect(),
      })
    }
  }

  fn from_rmw_message(msg: Self::RmwMsg) -> Self {
    Self {
      tracks: msg.tracks
          .into_iter()
          .map(super::msg::Tracking::from_rmw_message)
          .collect(),
    }
  }
}


// Corresponds to mini_pupper_interfaces__msg__FleetCommand

// This struct is not documented.
#[allow(missing_docs)]

#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct FleetCommand {

    // This member is not documented.
    #[allow(missing_docs)]
    pub stamp: builtin_interfaces::msg::Time,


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
    <Self as rosidl_runtime_rs::Message>::from_rmw_message(super::msg::rmw::FleetCommand::default())
  }
}

impl rosidl_runtime_rs::Message for FleetCommand {
  type RmwMsg = super::msg::rmw::FleetCommand;

  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> {
    match msg_cow {
      std::borrow::Cow::Owned(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
        stamp: builtin_interfaces::msg::Time::into_rmw_message(std::borrow::Cow::Owned(msg.stamp)).into_owned(),
        target_heading: msg.target_heading,
        forward_velocity: msg.forward_velocity,
        angular_velocity: msg.angular_velocity,
      }),
      std::borrow::Cow::Borrowed(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
        stamp: builtin_interfaces::msg::Time::into_rmw_message(std::borrow::Cow::Borrowed(&msg.stamp)).into_owned(),
      target_heading: msg.target_heading,
      forward_velocity: msg.forward_velocity,
      angular_velocity: msg.angular_velocity,
      })
    }
  }

  fn from_rmw_message(msg: Self::RmwMsg) -> Self {
    Self {
      stamp: builtin_interfaces::msg::Time::from_rmw_message(msg.stamp),
      target_heading: msg.target_heading,
      forward_velocity: msg.forward_velocity,
      angular_velocity: msg.angular_velocity,
    }
  }
}


