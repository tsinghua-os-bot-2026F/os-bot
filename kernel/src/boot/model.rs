use ax_errno::{AxError, AxResult};
use ax_fs_ng::vfs::{FS_CONTEXT, OpenOptions};

const MODEL: &[u8; 1_925_616] = include_bytes!("tennis384-raw.cvimodel");
const TEMPORARY: &str = "/tmp/.aka00-model.partial";
const DESTINATION: &str = "/tmp/aka00-384-20411c19.cvimodel";

pub(super) fn stage() -> AxResult<()> {
    let file = OpenOptions::new()
        .write(true)
        .create(true)
        .create_new(true)
        .mode(0o400)
        .open(&FS_CONTEXT.lock(), TEMPORARY)?
        .into_file()?;
    let result = (|| {
        let mut offset = 0;
        while offset < MODEL.len() {
            let written = file.write_at(&MODEL[offset..], offset as u64)?;
            if written == 0 {
                return Err(AxError::Io);
            }
            offset += written;
        }
        let size = MODEL.len() as u64;
        file.backend()?.set_len(size)?;
        if file.location().metadata()?.size != size || file.backend()?.len()? != size {
            return Err(AxError::InvalidData);
        }
        drop(file);
        FS_CONTEXT.lock().rename(TEMPORARY, DESTINATION)
    })();
    if result.is_err() {
        let _ = FS_CONTEXT.lock().remove_file(TEMPORARY);
    }
    result
}
