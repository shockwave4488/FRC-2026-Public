function updateDebugModeWidget() {
    var prevDebug = e_debug.classList.contains("active");
    var newDebug = (netTables.entries["/Dashboard/DebugMode"] === "true");
    if (prevDebug == newDebug) {
        return;
    }
    if (prevDebug) {
        e_debug.classList.remove("active");
    } else {
        e_debug.classList.add("active");
    }
}

var consoleMsg = "[Console]\n\n";
var consoleCmdSpacing = "\n> ";
var consoleCmd = "";
var e_consoleContent = document.getElementById("console_content");
e_consoleContent.oninput = () => {
    if (e_consoleContent.value.startsWith(consoleMsg + consoleCmdSpacing)) {
        consoleCmd = e_consoleContent.value.substring(consoleMsg.length + consoleCmdSpacing.length);
        if (consoleCmd.endsWith("\n")) {
            consoleCmd = consoleCmd.substring(0, consoleCmd.length - 1).replaceAll("_", " ");
            netTables.sendPacket("ConsoleAction", consoleCmd);
            consoleMsg += consoleCmdSpacing + consoleCmd + "\n";
            consoleCmd = "";
        } else {
            return;
        }
    }
    e_consoleContent.value = consoleMsg + consoleCmdSpacing + consoleCmd;
};
e_consoleContent.onkeydown = (event) => {
    if (event.keyCode == 35) { // End
        e_consoleContent.value += "\n";
        e_consoleContent.oninput();
    }
};

var e_fullscreen = document.getElementById("console_fullscreen");
e_fullscreen.onclick = () => {
    if (e_fullscreen.classList.contains("active")) {
        e_fullscreen.classList.remove("active");
        e_tabs.classList.remove("hidden");
    } else {
        e_fullscreen.classList.add("active");
        e_tabs.classList.add("hidden");
    }
};

var e_debug = document.getElementById("console_debug");
e_debug.onclick = () => {
    if (e_debug.classList.contains("active")) {
        e_debug.classList.remove("active");
        netTables.setTopicValue("/Dashboard/DebugMode", NT4_TYPESTR.BOOL, false, true);
    } else {
        e_debug.classList.add("active");
        netTables.setTopicValue("/Dashboard/DebugMode", NT4_TYPESTR.BOOL, true, true);
    }
};

var e_packetProtocol = document.getElementById("console_packet_protocol");
var e_packetProtocolDropdownOpen = document.getElementById("packet_protocol_dropdown_open");
var e_packetProtocolDropdown = document.getElementById("packet_protocol_dropdown");
function onClick(event) {
    if (!e_packetProtocol.contains(event.target)) {
        e_packetProtocolDropdownOpen.checked = false;
    }
}
e_packetProtocolDropdown.onchange = () => {
    if (e_packetProtocolDropdown.value == "Default") {
        netTables.setPacketProtocolToDefault();
    } else {
        netTables.setPacketProtocol(e_packetProtocolDropdown.value);
    }
};

var e_consoleClear = document.getElementById("console_clear");
e_consoleClear.onclick = () => {
    consoleMsg = "[Console]\n\n";
    e_consoleContent.value = consoleMsg + consoleCmdSpacing + consoleCmd;
};