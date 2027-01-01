// OpenArm 問題回報上傳
// 貼到 script.google.com 的新專案，取代原本的內容，把 SECRET 改成你自己的密碼，然後：
//   部署 → 新增部署作業 → 類型選「網頁應用程式」
//   執行身分：我　　誰可以存取：任何人
// 按「部署」並授權，把「網頁應用程式網址」和密碼填進 OpenArm GUI 的回報頁。
//
// 沒有這組密碼的人，就算拿到網址也傳不進來。密碼不要 commit 回 repo。

const SECRET = '改成你自己的密碼';
const FOLDER_NAME = 'OpenArm 問題回報';

function doPost(e) {
  try {
    const req = JSON.parse(e.postData.contents);
    if (req.secret !== SECRET) return reply({ok: false, error: '密碼錯誤'});
    const folder = getFolder();
    if (req.action === 'ping') return reply({ok: true, folder: folder.getUrl()});
    const blob = Utilities.newBlob(Utilities.base64Decode(req.data),
                                   req.mime || 'application/octet-stream', req.name);
    const file = folder.createFile(blob);
    return reply({ok: true, url: file.getUrl(), folder: folder.getUrl()});
  } catch (err) {
    return reply({ok: false, error: String(err)});
  }
}

function doGet() {
  return reply({ok: true, app: 'openarm-bug-upload'});
}

function getFolder() {
  const lock = LockService.getScriptLock();
  lock.waitLock(20000);
  try {
    const props = PropertiesService.getScriptProperties();
    const id = props.getProperty('FOLDER_ID');
    if (id) {
      try {
        const f = DriveApp.getFolderById(id);
        if (!f.isTrashed()) return f;
      } catch (err) {}
    }
    const f = DriveApp.createFolder(FOLDER_NAME);
    props.setProperty('FOLDER_ID', f.getId());
    return f;
  } finally {
    lock.releaseLock();
  }
}

function reply(obj) {
  return ContentService.createTextOutput(JSON.stringify(obj))
      .setMimeType(ContentService.MimeType.JSON);
}
