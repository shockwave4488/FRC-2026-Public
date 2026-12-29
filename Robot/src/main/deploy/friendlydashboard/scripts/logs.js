var LogCodes = {
    LOAD: "L",
    VIEW: "V",
    DELETE: "D"
};
var e_tabLogsList = document.getElementById("tab_logs_list");
var e_tabLogsViewerContent = document.getElementById("tab_logs_viewer_content");
var e_tabLogsViewerPath = document.getElementById("tab_logs_viewer_path");
var e_tabLogsViewerDownload = document.getElementById("tab_logs_viewer_download");
var e_tabLogsViewerActive = document.getElementById("tab_logs_viewer_active");
function loadLogs() {
    netTables.sendPacket("Logs", LogCodes.LOAD);
}
function addFolder(path, files, e_folder) {
    var parentSuffix = "";

    for (let {name: file, value} of files) {
        if (value === 0) {
            var e_name = document.createElement("text");
            e_name.setAttribute("id", "file_" + htmlIdEncode(path + file));
            e_name.appendChild(document.createTextNode(file));
            e_name.onclick = () => {
                netTables.sendPacket("Logs", LogCodes.VIEW + path + file);
            };
            e_folder.appendChild(e_name);

            if (file.endsWith(".matchtype")) {
                parentSuffix += " (" + file.substring(0, file.length - ".matchtype".length) + ")";
            }
            if (file.endsWith(".timestamp")) {
                var time = file.substring(0, file.length - ".timestamp".length);
                var timeInt = parseInt(time);
                if (!isNaN(timeInt)) {
                    var isoTime = new Date(timeInt - new Date().getTimezoneOffset() * 60000).toISOString();
                    time = isoTime.substring(0, isoTime.length - "Z".length).replace("T", " ").replaceAll(":", "-").replaceAll(".", "-");
                }
                parentSuffix += " (" + time + ")";
            }
        } else {
            var id = "folder_" + htmlIdEncode(path + file);

            var open = document.getElementById(id)?.checked;
            var e_checkbox = document.createElement("input");
            e_checkbox.setAttribute("type", "checkbox");
            e_checkbox.setAttribute("id", id);
            e_checkbox.setAttribute("hidden", "");
            if (open) {
                e_checkbox.setAttribute("checked", "");
            }
            e_folder.appendChild(e_checkbox);

            var e_name = document.createElement("label");
            e_name.setAttribute("for", id);
            e_folder.appendChild(e_name);

            var e_div = document.createElement("div");
            var suffix = addFolder(path + file + "/", value, e_div);
            e_name.appendChild(document.createTextNode(file + suffix));
            e_folder.appendChild(e_div);
        }
    }

    return parentSuffix;
}
function deleteAllLogs() {
    if (!confirm("Are you sure you want to delete all logs?"))
        return;
    netTables.sendPacket("Logs", LogCodes.DELETE);
}
function deleteOldLogs() {
    if (!confirm("Are you sure you want to delete old logs?"))
        return;
    netTables.sendPacket("Logs", LogCodes.DELETE + "\0");
}
function refreshLog() {
    netTables.sendPacket("Logs", LogCodes.VIEW + e_tabLogsViewerPath.innerText);
}
function deleteLog() {
    var path = e_tabLogsViewerPath.innerText;
    if (!confirm("Are you sure you want delete '" + path + "'?"))
        return;
    netTables.sendPacket("Logs", LogCodes.DELETE + path);
}