class NetworkTablesHandler {
    static GRAPH_LOCATION_OTHER = 0;
    static GRAPH_LOCATION_TABLE_ALL = 1;
    static GRAPH_LOCATION_TABLE_FAV = 2;
    constructor(updatePeriod, fastUpdatePeriod) {
        this.updatePeriod = updatePeriod;
        this.fastUpdatePeriod = fastUpdatePeriod;
        this.subs = [];
        this.entries = {};
        this.topics = {};
        this.graphs = {};
        this.packetProtocol = null;
        this.defaultPacketProtocol = null;
        this.packetListeners = {};
        this.connected = false;
        this.ready = false;
        this.ntClient = new NT4_Client(
            robotIP,
            this.onTopicAdded.bind(this),
            this.onTopicRemoved.bind(this),
            this.onTopicUpdated.bind(this),
            this.onConnected.bind(this),
            this.onDisconnected.bind(this));
    }
    onConnected() {
        // Clear previous data
        this.entries = {};
        this.topics = {};
        this.newTopics = {};
        e_tabTableAllContent.replaceChildren();
        e_tabTableFavContent.replaceChildren();

        // Listen to new data
        if (this.subs.length == 0) {
            this.subs.push(this.ntClient.subscribePeriodic(["/"], this.updatePeriod / 1000.0));
            this.subs.push(this.ntClient.subscribeAllSamples(["/Dashboard/Packets/"]));
        }

        this.defaultPacketProtocol = null;
        this.connected = true;
        updateConnectStatus();
    }
    onDisconnected() {
        // Don't clear entries until reconnect, as the network tables data is still useful
        this.connected = false;
        this.ready = false;
        updateConnectStatus();

        for (var graphs of Object.values(this.graphs)) {
            for (var graph of graphs) {
                graph.graph.addValue(null, getTime());
            }
        }
    }
    onTopicAdded(topic) {
        if (topic.name == "/Dashboard/Widgets") {
            return;
        }

        this.topics[topic.name] = topic;
        addTableRow(e_tabTableAllContent, topic.name, "Loading ...");
        if (favorites.includes(topic.name)) {
            addTableRow(e_tabTableFavContent, topic.name, "Loading ...");
        }
        var value = this.newTopics[topic.name];
        if (value !== undefined) {
            var timestamp = this.ntClient.getServerTime_us();
            this.ntClient.addSample(topic, timestamp, value);
            this.onTopicUpdated(topic, timestamp, value);
        }
        if (topic.name == "/Dashboard/Ready") {
            this.ready = true;
            updateConnectStatus();
        }

        var graphs = this.graphs[topic.name];
        if (graphs) {
            for (var graph of graphs) {
                if (graph.location == NetworkTablesHandler.GRAPH_LOCATION_OTHER) {
                    continue;
                }
                var e_table = (graph.location == NetworkTablesHandler.GRAPH_LOCATION_TABLE_ALL ? e_tabTableAllContent : e_tabTableFavContent);
                addTableRowDataElement(e_table, topic.name, graph.graph.canvas);
            }
        }
    }
    onTopicRemoved(topic) {
        if (topic.name == "/Dashboard/Widgets") {
            return;
        }

        delete this.entries[topic.name];
        delete this.topics[topic.name];
        removeTableRow(e_tabTableAllContent, topic.name);
        if (favorites.includes(topic.name)) {
            removeTableRow(e_tabTableFavContent, topic.name);
        }

        var graphs = this.graphs[topic.name];
        if (graphs) {
            for (var graph of graphs) {
                graph.graph.addValue(null, getTime());
            }
        }
    }
    onTopicUpdated(topic, timestamp, value) {
        if (topic.name == "/Dashboard/Widgets") {
            updateWidgets(value);
            return;
        }
        if (topic.name.startsWith("/Dashboard/Packets/")) {
            this.packetProtocol?.onNTPacket(topic.name, value);
        }
        if (["boolean", "int", "float", "double"].includes(topic.type)) {
            var graphs = this.graphs[topic.name];
            if (graphs) {
                var graphValue = (topic.type == "boolean" ? (value ? 1 : 0) : value);
                for (var i = 0; i < graphs.length; i++) {
                    graphs[i].graph.addValue(graphValue, getTime() + (timestamp - this.ntClient.getServerTime_us()) / 1000);
                }
            }
        }

        value = (value instanceof Object ? JSON.stringify(value) : value.toString());
        if (this.entries[topic.name] == value) {
            return;
        }
        this.entries[topic.name] = value;
        setTableRow(e_tabTableAllContent, topic.name, value);
        if (favorites.includes(topic.name)) {
            setTableRow(e_tabTableFavContent, topic.name, value);
        }

        if (topic.name == "/Dashboard/Ready") {
            this.ready = (value === "true");
            updateConnectStatus();
        } else if (topic.name == "/Dashboard/PacketProtocol") {
            if (this.defaultPacketProtocol == null) {
                this.defaultPacketProtocol = value;
            }
            if (this.packetProtocol == null || this.packetProtocol.getName() != value) {
                if (this.packetProtocol != null) {
                    this.packetProtocol.close();
                }
                this.packetProtocol = packetProtocols[value] ?? null;
                if (this.packetProtocol != null) {
                    this.packetProtocol = this.packetProtocol();
                }
                updateConnectStatus();
            }
            if (e_packetProtocolDropdown.value != "Default") {
                this.requestedPacketProtocol = e_packetProtocolDropdown.value;
            }
            if (this.requestedPacketProtocol != undefined && this.requestedPacketProtocol != value) {
                this.setPacketProtocol(this.requestedPacketProtocol);
            }
        } else if (topic.name == "/Dashboard/DebugMode") {
            updateDebugModeWidget();
        } else if (topic.name == "/SmartDashboard/Selected Robot" ||
                topic.name == "/SmartDashboard/GIT_SHA" ||
                topic.name == "/SmartDashboard/GIT_BRANCH") {
            var robotName = this.entries["/SmartDashboard/Selected Robot"];
            var gitSha = this.entries["/SmartDashboard/GIT_SHA"];
            var gitBranch = this.entries["/SmartDashboard/GIT_BRANCH"];
            if (robotName && gitSha && gitBranch) {
                document.getElementById("robot_name").replaceChildren(document.createTextNode(
                    robotName + " (" + (gitBranch == "HEAD" ? "" : gitBranch + ": ") + gitSha.substring(0, 8) + ")"));
            }
        } else if (topic.name == "/SmartDashboard/Alerts/errors") {
            updateAlerts("error", JSON.parse(value));
        } else if (topic.name == "/SmartDashboard/Alerts/warnings") {
            updateAlerts("warning", JSON.parse(value));
        } else if (topic.name == "/SmartDashboard/Alerts/infos") {
            updateAlerts("info", JSON.parse(value));
        }
        widgets.forEach(widget => widget.notifyListeners(topic.name, value));
    }
    registerGraph(name, graph, location = NetworkTablesHandler.GRAPH_LOCATION_OTHER) {
        (this.graphs[name] ??= []).push({graph: graph, location: location});
    }
    unregisterGraph(name, graph) {
        var graphs = this.graphs[name];
        if (!graphs) {
            return false;
        }
        for (var i = 0; i < graphs.length; i++) {
            if (graphs[i].graph === graph) {
                graphs.splice(i, 1);
                return true;
            }
        }
        return false;
    }
    useCustomUpdatePeriod(name, period, overwriteFaster = false) {
        // Remove old custom period subscriber
        for (var i = this.subs.length - 1; i >= 0; i--) {
            var topics = this.subs[i].topics;
            if (topics.size == 1 && topics.has(name)) {
                var sub = this.subs[i];
                if (overwriteFaster || !sub.options.all && period / 1000.0 < sub.options.periodicRate_s) {
                    this.ntClient.unSubscribe(sub);
                    this.subs.splice(i, 1);
                    break;
                } else {
                    return;
                }
            }
        }
        
        // Add new subscriber
        this.subs.push(this.ntClient.subscribePeriodic([name], period / 1000.0));
    }
    useFastUpdatePeriod(name, overwriteFaster = false) {
        this.useCustomUpdatePeriod(name, this.fastUpdatePeriod, overwriteFaster);
    }
    setTopicValue(name, type, value, retained = false) {
        var topic = this.topics[name];
        if (!topic) {
            this.newTopics[name] = value;
            topic = this.ntClient.publishNewTopic(name, type);
            if (retained) {
                this.ntClient.setProperties(topic, false, true);
            }
        } else {
            if (topic.pubuid == 0) {
                this.ntClient.publishTopic(topic);
            }
            var timestamp = this.ntClient.getServerTime_us();
            this.ntClient.addSample(topic, timestamp, value);
            this.onTopicUpdated(topic, timestamp, value);
        }
    }

    setPacketProtocol(protocol) {
        if (!this.isPacketProtocolConnected()) {
            this.requestedPacketProtocol = protocol;
            return;
        }
        if (this.packetProtocol.getName() == protocol) {
            return;
        }
        this.requestedPacketProtocol = null;
        this.packetProtocol.sendPacket("SetPacketProtocol", protocol);
    }
    setPacketProtocolToDefault() {
        if (this.defaultPacketProtocol == null) {
            this.requestedPacketProtocol = null;
        } else {
            this.setPacketProtocol(this.defaultPacketProtocol);
        }
    }
    getPacketProtocolName() {
        if (this.packetProtocol == null) {
            return null;
        }
        return this.packetProtocol.getName();
    }
    isPacketProtocolConnected() {
        if (this.packetProtocol == null) {
            return false;
        }
        return this.packetProtocol.isConnected(this);
    }
    addPacketListener(name, listener) {
        (this.packetListeners[name] ??= []).push(listener);
    }
    receivePacket(name, value) {
        var listeners = this.packetListeners[name];
        if (listeners) {
            for (var listener of listeners) {
                listener(value);
            }
        }
    }
    sendPacket(name, value) {
        if (this.packetProtocol != null) {
            return this.packetProtocol.sendPacket(name, value);
        }
        console.warn("Attempted to send packet '" + name + "' without a protocol!");
    }
}

class PacketProtocol {
    getName() {
        throw new Error("Must be implemented");
    }
    isConnected(netTables) {
        throw new Error("Must be implemented");
    }
    onNTPacket(name, value) {}
    sendPacket(name, value) {
        throw new Error("Must be implemented");
    }
    close() {}
}

class NetworkTablePacketProtocol extends PacketProtocol {
    constructor() {
        super();
        this.randNames = {};
    }
    getName() {
        return "NetworkTable";
    }
    isConnected(netTables) {
        return netTables.connected;
    }
    onNTPacket(name, value) {
        netTables.receivePacket(name.substring(name.indexOf(":") + 1), value.substring(value.indexOf(":") + 1));
    }
    sendPacket(name, value) {
        netTables.setTopicValue("/Dashboard/Packets/" + (this.randNames[name] ??= this._genRandHex() + ":" + name), NT4_TYPESTR.STR, this._genRandHex() + ":" + value);
    }
    _genRandHex() {
        return Math.floor(Math.random() * 2**32).toString(16);
    }
}

class WebSocketPacketProtocol extends PacketProtocol {
    static types = ["unassigned", "boolean", "double", "string", "raw",
            "boolean[]", "double[]", "string[]", "integer", "float", "integer[]", "float[]"];
    constructor(...ports) {
        super();
        this.ports = ports;
        this.closed = false;
        this._initSocket(0);
    }
    _initSocket(portIndex) {
        this.socket = new WebSocket("ws://" + robotIP + ":" + this.ports[portIndex]);
        this.socket.binaryType = "arraybuffer";
        this.socket.addEventListener("open", event => {
            this.connected = true;
            updateConnectStatus();
        });
        this.socket.addEventListener("close", event => {
            this.connected = false;
            updateConnectStatus();
            if (!this.closed) {
                this._initSocket((portIndex + 1) % this.ports.length);
            }
        });
        this.socket.addEventListener("message", event => {
            var packet = msgpack.deserialize(new Uint8Array(event.data), {multiple: true});
            var name = packet[0];
            var value = packet[1];
            netTables.receivePacket(name, value);
        });
        this.socket.addEventListener("error", event => {
            console.error("WebSocket Error: " + JSON.stringify(event));
        });
    }
    getName() {
        return "WebSocket";
    }
    isConnected(netTables) {
        return this.connected;
    }
    sendPacket(name, value) {
        if (!this.connected) {
            console.warn("Attempted to send packet '" + name + "' while disconnected!");
            return;
        }
        this.socket.send(msgpack.serialize([
            name,
            value
        ], {multiple: true}));
    }
    close() {
        this.closed = true;
        this.socket.close();
    }
}

var packetProtocols = {
    NetworkTable: () => new NetworkTablePacketProtocol(),
    WebSocket: () => new WebSocketPacketProtocol(5809, 5807, 5806)
};

// Update every 200ms, fast update every 50ms
var netTables = new NetworkTablesHandler(200, 50);

netTables.addPacketListener("WidgetR2D", msg => {
    msg = msgpack.deserialize(Uint8Array.from(atob(msg), b => b.codePointAt(0)), {multiple: true}); // From base64
    var id = msg.shift();
    var widget = widgets.get(id);
    if (widget === undefined) {
        console.warn("Received packet with invalid id '" + id + "'");
        return;
    }
    widget.handlePacket(msg);
});

function refreshConsoleContent() {
    var scrolledToBottom = (e_consoleContent.clientHeight + e_consoleContent.scrollTop >= e_consoleContent.scrollHeight - 4);

    e_consoleContent.value = consoleMsg;
    consoleMsg = e_consoleContent.value; // Textareas may trim some whitespace
    e_consoleContent.value += consoleCmdSpacing + consoleCmd;

    if (scrolledToBottom) {
        e_consoleContent.scrollTop = e_consoleContent.scrollHeight;
    }
}
netTables.addPacketListener("ConsoleMsg", msg => {
    consoleMsg += msg;
    if (document.visibilityState == "visible") {
        refreshConsoleContent();
    }
});
document.addEventListener("visibilitychange", () => {
    if (document.visibilityState == "visible") {
        refreshConsoleContent();
    }
});

netTables.addPacketListener("LogsResponse", msg => {
    var code = msg.charAt(0);
    var response = msg.substring(1);
    switch (code) {
        case LogCodes.LOAD:
            function sortLogs(files) {
                if (files === 0) {
                    return 0;
                }
                var output = [];
                for (var file in files) {
                    output.push({name: file, value: sortLogs(files[file])});
                }
                output.sort(({name: a}, {name: b}) => (a < b) ? -1 : (a > b) ? 1 : 0);
                return output;
            }
            var temp = document.createElement("div");
            addFolder("", sortLogs(JSON.parse(response)), temp);
            e_tabLogsList.replaceChildren(...temp.children);
            break;
        case LogCodes.VIEW:
            var seperator = response.indexOf("\0");
            var file = response.substring(0, seperator);
            var content = response.substring(seperator + 1);
            e_tabLogsViewerPath.innerText = file;
            e_tabLogsViewerContent.innerText = content;
            e_tabLogsViewerDownload.setAttribute("href", "logs/" + file);
            e_tabLogsViewerActive.checked = true;
            break;
        case LogCodes.DELETE:
            var errorCode = parseInt(response.charAt(0));
            var file = response.substring(1);
            switch (errorCode) {
                case 0: // Success
                    document.getElementById("file_" + htmlIdEncode(file)).remove();
                    if (e_tabLogsViewerPath.innerText == file) {
                        e_tabLogsViewerActive.checked = false;
                    }
                    break;
                case 1: // File in use
                    alert("Cannot delete a log file currently in use: " + file);
                    break;
                case 2: // Error deleting
                    alert("There was an error deleting the log file: " + file);
                    break;
            }
            break;
    }
});