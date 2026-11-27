//! The camera's devices, found through sysfs.

use std::fs;
use std::io;
use std::os::fd::AsRawFd;
use std::path::{Path, PathBuf};
use std::time::{Duration, Instant};

use crate::sys;

const VENDOR: u16 = 0x2b03;
/// (video product, hidraw product, model). The original ZED has no IMU.
const MODELS: [(u16, u16, &str); 3] = [
    (0xf880, 0xf881, "ZED 2i"),
    (0xf780, 0xf781, "ZED 2"),
    (0xf682, 0xf681, "ZED Mini"),
];

/// One camera's devices.
#[derive(Clone, Debug)]
pub struct Devices {
    pub model: &'static str,
    /// The V4L2 capture node.
    pub video: PathBuf,
    /// The IMU's hidraw node.
    pub hid: PathBuf,
    /// The camera's serial number, from the IMU's USB interface (the video's is not the camera's).
    pub serial: Option<String>,
}

/// The one ZED attached. Err if there is none, or more than one (then name the devices).
///
/// When a ZED's video is there but its hidraw node is not, the IMU's USB interface has likely lost
/// its kernel driver to the ZED SDK, which detaches it and leaves it so when it closes the camera:
/// this gives it back (see [`reattach_hid`]) and waits for the node.
pub fn find() -> io::Result<Devices> {
    let videos = videos()?;
    let mut hids = hid_nodes()?;
    if missing_hid(&videos, &hids) && reattach_hid()? > 0 {
        let t0 = Instant::now();
        loop {
            hids = hid_nodes()?;
            // udev sets the node's mode just after it appears: wait until it opens
            let ready = !missing_hid(&videos, &hids)
                && hids.iter().all(|(_, path, _)| {
                    fs::OpenOptions::new()
                        .read(true)
                        .write(true)
                        .open(path)
                        .is_ok()
                });
            if ready || t0.elapsed() > Duration::from_secs(3) {
                break;
            }
            std::thread::sleep(Duration::from_millis(50));
        }
    }
    let mut found = Vec::new();
    for (video_product, video) in &videos {
        let Some(&(_, hid_product, model)) = MODELS.iter().find(|m| m.0 == *video_product) else {
            continue;
        };
        for (product, hid, serial) in &hids {
            if *product == hid_product {
                found.push(Devices {
                    model,
                    video: video.clone(),
                    hid: hid.clone(),
                    serial: serial.clone(),
                });
            }
        }
    }
    match found.len() {
        1 => Ok(found.remove(0)),
        0 => Err(io::Error::new(
            io::ErrorKind::NotFound,
            format!(
                "no ZED with an IMU found (video nodes {}, hidraw nodes {})",
                videos.len(),
                hids.len()
            ),
        )),
        _ => Err(io::Error::other(format!(
            "{} ZEDs found: name the devices: {found:?}",
            found.len()
        ))),
    }
}

/// A ZED's video whose IMU has no hidraw node.
fn missing_hid(videos: &[(u16, PathBuf)], hids: &[(u16, PathBuf, Option<String>)]) -> bool {
    videos.iter().any(|(video_product, _)| {
        MODELS
            .iter()
            .find(|m| m.0 == *video_product)
            .is_some_and(|m| !hids.iter().any(|h| h.0 == m.1))
    })
}

/// `struct usbdevfs_ioctl` (linux/usbdevice_fs.h).
#[repr(C)]
struct UsbdevfsIoctl {
    ifno: libc::c_int,
    ioctl_code: libc::c_int,
    data: *mut libc::c_void,
}

const USBDEVFS_IOCTL: libc::c_ulong =
    sys::ioc(sys::READ | sys::WRITE, b'U', 18, size_of::<UsbdevfsIoctl>());
const USBDEVFS_CONNECT: libc::c_ulong = sys::ioc(0, b'U', 23, 0);

/// Gives every ZED IMU interface without a kernel driver back to the kernel (usbhid, which makes
/// its hidraw node), as libusb's `libusb_attach_kernel_driver` does. The ZED SDK detaches the
/// driver to talk to the IMU itself and does not attach it again when it closes the camera; until
/// then, or a replug, there is no hidraw node. Needs write access to the camera's
/// `/dev/bus/usb/BBB/DDD` node, which Stereolabs' udev rule (`99-slabs.rules`) gives everyone.
/// Returns how many interfaces it gave back.
pub fn reattach_hid() -> io::Result<usize> {
    let mut done = 0;
    let Ok(entries) = fs::read_dir("/sys/bus/usb/devices") else {
        return Ok(0);
    };
    for entry in entries {
        let dev = entry?.path();
        if read_hex(&dev.join("idVendor")) != Some(VENDOR)
            || !read_hex(&dev.join("idProduct")).is_some_and(|p| MODELS.iter().any(|m| m.1 == p))
        {
            continue;
        }
        let name = dev.file_name().unwrap().to_string_lossy().into_owned();
        // Its interfaces: <device>:<configuration>.<interface>
        for intf in fs::read_dir(&dev)? {
            let intf = intf?.path();
            let is_interface = intf
                .file_name()
                .is_some_and(|f| f.to_string_lossy().starts_with(&format!("{name}:")));
            if !is_interface
                || read_hex(&intf.join("bInterfaceClass")) != Some(0x03)
                || intf.join("driver").exists()
            {
                continue;
            }
            let Some(ifno) = read_hex(&intf.join("bInterfaceNumber")) else {
                continue;
            };
            let number = |f: &str| -> io::Result<u32> {
                fs::read_to_string(dev.join(f))?
                    .trim()
                    .parse()
                    .map_err(|_| {
                        io::Error::other(format!("{}: not a number", dev.join(f).display()))
                    })
            };
            let node = format!(
                "/dev/bus/usb/{:03}/{:03}",
                number("busnum")?,
                number("devnum")?
            );
            let file = fs::OpenOptions::new()
                .read(true)
                .write(true)
                .open(&node)
                .map_err(|e| {
                    io::Error::new(
                        e.kind(),
                        format!(
                            "the ZED's IMU has no kernel driver (the ZED SDK detached it), and {node} \
                             can't be opened to attach it again ({e}): replug the camera, or install \
                             Stereolabs' udev rules"
                        ),
                    )
                })?;
            let mut request = UsbdevfsIoctl {
                ifno: ifno.into(),
                ioctl_code: USBDEVFS_CONNECT as libc::c_int,
                data: std::ptr::null_mut(),
            };
            sys::ioctl(file.as_raw_fd(), USBDEVFS_IOCTL, &mut request).map_err(|e| {
                io::Error::new(
                    e.kind(),
                    format!("attaching the kernel's driver to the ZED's IMU ({node}): {e}"),
                )
            })?;
            done += 1;
        }
    }
    Ok(done)
}

/// zed-open-capture's `REP_ID_REQUEST_SET` with `RQ_CMD_RST` (its `resetSensorModule`): the
/// camera's MCU restarts, and the video's chip (the OV580) with it.
const RESET_REPORT: [u8; 2] = [0x21, 0xe1];
/// How long the camera has to leave the bus after the reset (ZED 2i: the IMU at once, the video
/// 0.45 s later), and then to be back with its nodes open (1.1 s after the reset).
const RESET_LEAVE: Duration = Duration::from_secs(3);
const RESET_BACK: Duration = Duration::from_secs(10);

/// Restarts the camera as unplugging and plugging it in again would: its MCU restarts, and the
/// video's chip with it (zed-open-capture's `resetSensorModule`). Sent through the IMU's hidraw
/// node, so it needs no access to the camera's USB devices, and works when the video does not
/// answer or has left the bus. Close the camera first: both its USB devices leave the bus and come
/// back under new numbers. Returns the camera's devices again (as [`find`]) once their nodes
/// open: ~1.1 s on a ZED 2i.
///
/// Err, without restarting it: NotFound if no ZED's MCU (its IMU's hidraw node) is there, or more
/// than one; ResourceBusy if another program has the camera's video (its stream would stop too: a
/// second program that cannot open the camera must not restart it). Err if the camera did not
/// leave the bus, or did not come back within 10 s.
///
/// It brings back video that stopped with USB protocol errors (-71) and stays so when opened
/// again, or that left the bus and stays off it: see `docs/measurements.md`. [`Recovery`] decides
/// when.
pub fn reset() -> io::Result<Devices> {
    let mut hids: Vec<PathBuf> = hid_nodes()?
        .into_iter()
        .filter(|(product, _, _)| MODELS.iter().any(|m| m.1 == *product))
        .map(|(_, path, _)| path)
        .collect();
    if hids.len() != 1 {
        return Err(io::Error::new(
            io::ErrorKind::NotFound,
            format!("{} ZED MCUs (IMU hidraw nodes) found, not one", hids.len()),
        ));
    }
    let hid = hids.remove(0);
    // A node that does not open (it is leaving the bus, say) streams to no other program
    for (_, video) in videos()? {
        if crate::video::in_use(&video).unwrap_or(false) {
            return Err(io::Error::new(
                io::ErrorKind::ResourceBusy,
                format!(
                    "another program has the camera's video ({}): not restarting it",
                    video.display()
                ),
            ));
        }
    }
    let before = usb_devices();
    let file = fs::OpenOptions::new()
        .read(true)
        .write(true)
        .open(&hid)
        .map_err(|e| io::Error::new(e.kind(), format!("open {}: {e}", hid.display())))?;
    let mut report = RESET_REPORT;
    // The MCU restarts before it answers: the request fails (EPIPE), as zed-open-capture expects
    let _ = sys::ioctl(
        file.as_raw_fd(),
        sys::hidiocsfeature(report.len()),
        report.as_mut_ptr(),
    );
    drop(file);

    // Every device of the camera leaves the bus (or is back under another number) ...
    let t0 = Instant::now();
    let mut staying = before;
    loop {
        let now = usb_devices();
        staying.retain(|d| now.contains(d));
        if staying.is_empty() {
            break;
        }
        if t0.elapsed() > RESET_LEAVE {
            return Err(io::Error::other(format!(
                "the camera did not restart: still on the bus after {} s: {}",
                RESET_LEAVE.as_secs(),
                staying
                    .iter()
                    .map(|(name, _)| name.as_str())
                    .collect::<Vec<_>>()
                    .join(", ")
            )));
        }
        std::thread::sleep(Duration::from_millis(20));
    }
    // ... and comes back: its video and hidraw nodes, both open
    loop {
        let (videos, hids) = (videos()?, hid_nodes()?);
        let opens = |path: &Path| {
            fs::OpenOptions::new()
                .read(true)
                .write(true)
                .open(path)
                .is_ok()
        };
        if !videos.is_empty()
            && !missing_hid(&videos, &hids)
            && videos.iter().all(|(_, path)| opens(path))
            && hids.iter().all(|(_, path, _)| opens(path))
        {
            return find();
        }
        if t0.elapsed() > RESET_BACK {
            return Err(io::Error::new(
                io::ErrorKind::NotFound,
                format!(
                    "the camera did not come back within {} s of its restart",
                    RESET_BACK.as_secs()
                ),
            ));
        }
        std::thread::sleep(Duration::from_millis(20));
    }
}

/// How long the video may be off the bus, the camera's MCU on it, before [`Recovery`] restarts the
/// camera: it is normally back within a second (it leaves the bus when its chip resets).
const VIDEO_GONE: Duration = Duration::from_secs(3);

/// When to restart a camera that does not open ([`reset`]): call [`Recovery::failed`] after each
/// failed open, [`Recovery::opened`] after one that worked. It restarts the camera at once when
/// its video is there but did not open (stopped with USB protocol errors, say), and when its video
/// has been off the bus for 3 s while its MCU is on it; not when the whole camera is gone
/// (unplugged), nor while another program has its video.
#[derive(Debug, Default)]
pub struct Recovery {
    video_gone_since: Option<Instant>,
}

impl Recovery {
    pub fn new() -> Recovery {
        Recovery::default()
    }

    /// After a failed open: restarts the camera if it is time to. Ok(Some(devices)) when it did,
    /// Ok(None) when it is not time (or there is no camera to restart), Err when the restart
    /// failed or was refused (another program has the video).
    pub fn failed(&mut self) -> io::Result<Option<Devices>> {
        if find().is_err() {
            // The video (or the whole camera) is off the bus
            let since = *self.video_gone_since.get_or_insert_with(Instant::now);
            if since.elapsed() < VIDEO_GONE {
                return Ok(None);
            }
        }
        self.video_gone_since = None;
        match reset() {
            Ok(devices) => Ok(Some(devices)),
            Err(e) if e.kind() == io::ErrorKind::NotFound => Ok(None),
            Err(e) => Err(e),
        }
    }

    /// After an open that worked.
    pub fn opened(&mut self) {
        self.video_gone_since = None;
    }
}

/// (sysfs name, device number) of each Stereolabs USB device of a known model, video and IMU.
fn usb_devices() -> Vec<(String, u32)> {
    let mut out = Vec::new();
    let Ok(entries) = fs::read_dir("/sys/bus/usb/devices") else {
        return out;
    };
    for entry in entries.flatten() {
        let dev = entry.path();
        let known = read_hex(&dev.join("idProduct"))
            .is_some_and(|p| MODELS.iter().any(|m| m.0 == p || m.1 == p));
        if read_hex(&dev.join("idVendor")) != Some(VENDOR) || !known {
            continue;
        }
        if let Some(devnum) = fs::read_to_string(dev.join("devnum"))
            .ok()
            .and_then(|s| s.trim().parse().ok())
        {
            out.push((entry.file_name().to_string_lossy().into_owned(), devnum));
        }
    }
    out
}

fn read_hex(path: &Path) -> Option<u16> {
    u16::from_str_radix(fs::read_to_string(path).ok()?.trim(), 16).ok()
}

/// (product, /dev/videoN) of each Stereolabs capture node (V4L2 index 0; 1 is the metadata).
fn videos() -> io::Result<Vec<(u16, PathBuf)>> {
    let mut out = Vec::new();
    for entry in fs::read_dir("/sys/class/video4linux")? {
        let dir = entry?.path();
        let usb = dir.join("device/..");
        if read_hex(&usb.join("idVendor")) != Some(VENDOR)
            || fs::read_to_string(dir.join("index"))
                .map(|s| s.trim() != "0")
                .unwrap_or(true)
        {
            continue;
        }
        if let Some(product) = read_hex(&usb.join("idProduct")) {
            out.push((product, Path::new("/dev").join(dir.file_name().unwrap())));
        }
    }
    out.sort();
    Ok(out)
}

/// (product, /dev/hidrawN, serial) of each Stereolabs hidraw node.
fn hid_nodes() -> io::Result<Vec<(u16, PathBuf, Option<String>)>> {
    let mut out = Vec::new();
    let Ok(entries) = fs::read_dir("/sys/class/hidraw") else {
        return Ok(out);
    };
    for entry in entries {
        let dir = entry?.path();
        let Ok(uevent) = fs::read_to_string(dir.join("device/uevent")) else {
            continue;
        };
        let (mut id, mut serial) = (None, None);
        for line in uevent.lines() {
            if let Some(v) = line.strip_prefix("HID_ID=") {
                // bus:vendor:product, e.g. 0003:00002B03:0000F881
                let mut parts = v
                    .split(':')
                    .skip(1)
                    .map(|p| u32::from_str_radix(p, 16).ok());
                id = parts.next().flatten().zip(parts.next().flatten());
            } else if let Some(v) = line.strip_prefix("HID_UNIQ=") {
                serial = Some(v.to_string()).filter(|s| !s.is_empty());
            }
        }
        if let Some((vendor, product)) = id
            && vendor == VENDOR as u32
        {
            out.push((
                product as u16,
                Path::new("/dev").join(dir.file_name().unwrap()),
                serial,
            ));
        }
    }
    out.sort();
    Ok(out)
}
