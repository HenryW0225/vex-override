require('dotenv').config();
const { WebClient } = require('@slack/web-api');
const token = process.env.SLACK_TOKEN;
// console.log(token);
const web = new WebClient(token);

async function sendFiles(msg, files, channelId = 'C07DNFNR0GP') {
  const result = await web.filesUploadV2({
    channel_id: channelId,
    initial_comment: msg,
    file_uploads: files.map(e => {
      return {
        file: e,
        filename: e.substring(e.lastIndexOf('/')+1)
      }
    })
  });

  console.log('File uploaded:', result.files);
}

module.exports = sendFiles;