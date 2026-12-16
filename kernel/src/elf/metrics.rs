use alloc::{format, string::String};
use core::time::Duration;

use ax_sync::Mutex;

struct Metrics {
    model_ok: bool,
    model_us: u64,
    model_ready_us: u64,
    loads: u64,
    first_load_us: u64,
    last_load_us: u64,
    last_ready_us: u64,
}

static METRICS: Mutex<Metrics> = Mutex::new(Metrics {
    model_ok: false,
    model_us: 0,
    model_ready_us: 0,
    loads: 0,
    first_load_us: 0,
    last_load_us: 0,
    last_ready_us: 0,
});

pub(crate) fn record_model(begin: Duration, ready: Duration, ok: bool) {
    let mut metrics = METRICS.lock();
    metrics.model_ok = ok;
    metrics.model_us = ready.saturating_sub(begin).as_micros() as u64;
    metrics.model_ready_us = ready.as_micros() as u64;
}

pub(super) fn record_load(begin: Duration, ready: Duration) {
    let mut metrics = METRICS.lock();
    metrics.last_load_us = ready.saturating_sub(begin).as_micros() as u64;
    metrics.last_ready_us = ready.as_micros() as u64;
    if metrics.loads == 0 {
        metrics.first_load_us = metrics.last_load_us;
    }
    metrics.loads += 1;
}

pub(crate) fn loader_metrics() -> String {
    let metrics = METRICS.lock();
    format!(
        "model_ok={} stage_us={} model_ready_us={} akars_loads={} first_load_us={} last_load_us={} last_ready_us={} rr_slice_us=1000\n",
        metrics.model_ok,
        metrics.model_us,
        metrics.model_ready_us,
        metrics.loads,
        metrics.first_load_us,
        metrics.last_load_us,
        metrics.last_ready_us,
    )
}
