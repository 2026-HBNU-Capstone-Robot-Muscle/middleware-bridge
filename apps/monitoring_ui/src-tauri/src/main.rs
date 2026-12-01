#![cfg_attr(not(debug_assertions), windows_subsystem = "windows")]

#[tauri::command]
async fn restart_leap_hand() -> Result<(), String> {
    tauri::async_runtime::spawn_blocking(restart_leap_process)
        .await
        .map_err(|error| error.to_string())?
}

#[cfg(windows)]
fn restart_leap_process() -> Result<(), String> {
    use std::{env, os::windows::process::CommandExt, path::PathBuf, process::Command};

    let start = match env::var_os("MIDDLEWARE_BRIDGE_GUI_ROOT") {
        Some(root) => PathBuf::from(root),
        None => env::current_dir().map_err(|error| error.to_string())?,
    };
    let relative_script = "scripts/windows/restart_leap_node.ps1";
    let root = start
        .ancestors()
        .find(|path| path.join(relative_script).is_file())
        .ok_or("start.bat으로 실행한 프로젝트를 찾을 수 없습니다.")?;
    let output = Command::new("powershell.exe")
        .args([
            "-NoProfile",
            "-NonInteractive",
            "-ExecutionPolicy",
            "Bypass",
            "-File",
            relative_script,
        ])
        .current_dir(root)
        .creation_flags(0x08000000) // CREATE_NO_WINDOW
        .output()
        .map_err(|error| error.to_string())?;
    if output.status.success() {
        return Ok(());
    }
    let detail = String::from_utf8_lossy(&output.stdout);
    Err(detail
        .lines()
        .last()
        .unwrap_or("LEAP 재시작에 실패했습니다.")
        .to_owned())
}

#[cfg(not(windows))]
fn restart_leap_process() -> Result<(), String> {
    Err("LEAP 노드 재시작은 Windows에서 사용할 수 있습니다.".into())
}

fn main() {
    tauri::Builder::default()
        .invoke_handler(tauri::generate_handler![restart_leap_hand])
        .run(tauri::generate_context!())
        .expect("Tauri application failed to start");
}
