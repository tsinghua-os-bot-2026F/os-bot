#[cfg(test)]
pub(crate) mod commands {
    use std::cell::RefCell;
    #[derive(Debug, PartialEq)]
    pub enum Event {
        Motor(u8, Vec<u8>),
        Servo(String),
    }
    thread_local! {static EVENTS:RefCell<Vec<Event>>=const {RefCell::new(Vec::new())};}
    pub fn record(event: Event) {
        EVENTS.with_borrow_mut(|events| events.push(event));
    }
    pub fn take() -> Vec<Event> {
        EVENTS.take()
    }
}

pub mod arm;
pub mod bucket;
pub mod camera;
mod command_trace;
pub mod config;
pub mod detector;
pub mod frame_feed;
pub mod geometry;
pub mod image_bridge;
pub mod lag_cal;
pub mod linux;
pub mod motor;
pub mod navigation;
pub mod odometry;
pub mod pinmux;
pub mod planner;
mod race_trace;
pub mod robot;
pub mod route;
pub mod serial;
pub mod tpu;
#[cfg(feature = "web")]
pub mod web;
pub mod world_map;
