class Widget {
    constructor(msg) {
        this.id = msg.shift();
        this.sizeLocked = msg.shift();
        this.ntListeners = {};

        widgets.set(this.id, this);
    }
    registerListener(name, listener) {
        if (name instanceof Array) {
            for (var entry of name) {
                this.registerListener(entry, listener);
            }
            return;
        }
        (this.ntListeners[name] ??= []).push(listener);
    }
    notifyListeners(name, value) {
        name = name.split("/");
        var listenersName = "";
        while (name.length > 0) {
            listenersName += name.shift() + (name.length == 0 ? "" : "/");
            var listeners = this.ntListeners[listenersName];
            if (listeners != null) {
                for (var listener of listeners) {
                    listener(value, name);
                }
            }
        }
    }
    build() {
        throw new Error("Widget#build must be implemented!");
    }
    cleanup() {}
    handlePacket(msg) {}
    sendPacket(...payload) {
        var packet = new Uint8Array(msgpack.serialize([this.id, ...payload], {multiple: true}));
        netTables.sendPacket("WidgetD2R", btoa(String.fromCodePoint(...packet))); // To base64
    }
}

class GroupWidget extends Widget {
    static GENERIC_CONTAINER = "group group_vertical group_stretched group_bordered".split(" ");
    constructor(msg) {
        super(msg);
        this.vertical = msg.shift();
        this.stretched = msg.shift();
        this.bordered = msg.shift();
        this.widgets = [];
        for (var i = 0, num = msg.shift(); i < num; i++) {
            this.widgets.push(new (widgetNames[msg.shift()])(msg));
        }
    }
    build() {
        var div = document.createElement("div");
        div.classList.add("group");
        div.classList.add("group_" + (this.vertical ? "vertical" : "horizontal"));
        div.classList.add("group_" + (this.stretched ? "stretched" : "unstretched"));
        div.classList.add("group_" + (this.bordered ? "bordered" : "borderless"));
        for (var widget of this.widgets) {
            var builtWidget = widget.build();
            if (this.stretched && widget.sizeLocked) {
                builtWidget.classList.add("size_locked");
            }
            div.appendChild(builtWidget);
        }
        if (!this.bordered) {
            var wrapper = document.createElement("div");
            wrapper.appendChild(div);
            div = wrapper;
        }
        return div;
    }
}

class AbstractSelectionWidget extends Widget {
    constructor(type, msg) {
        super(msg);
        this.type = type;
        this.name = msg.shift();
        this.path = msg.shift();
        this.registerListener([
            this.path + "/active",
            this.path + "/default",
            this.path + "/options"
        ], () => this.update());
    }
    build() {
        var div = document.createElement("div");
        div.classList.add("abstract_selection");
        div.classList.add(this.type);
        div.appendChild(document.createTextNode(this.name + ":\u00A0"));
        div.appendChild(this.buildInteractable());
        return div;
    }
    update() {
        var selectActive = netTables.entries[this.path + "/active"];
        var selectDefault = netTables.entries[this.path + "/default"];
        var selectOptions = netTables.entries[this.path + "/options"];
        if (selectActive === undefined || selectDefault === undefined || selectOptions === undefined) {
            return;
        }
        selectOptions = JSON.parse(selectOptions);

        this.updateInteractable(selectActive, selectDefault, selectOptions);
    }
    buildInteractable() {
        throw new Error("AbstractSelectionWidget#buildInteractable must be implemented!");
    }
    updateInteractable(selectActive, selectDefault, selectOptions) {
        throw new Error("AbstractSelectionWidget#updateInteractable must be implemented!");
    }
    getSelected() {
        throw new Error("AbstractSelectionWidget#getSelected must be implemented!");
    }
}

class DropdownWidget extends AbstractSelectionWidget {
    constructor(msg) {
        super("dropdown", msg);
    }
    buildInteractable() {
        this.select = document.createElement("select");
        this.select.onchange = () => {
            netTables.setTopicValue(this.path + "/selected", NT4_TYPESTR.STR, this.select.value);
        };
        this.update();

        return this.select;
    }
    updateInteractable(selectActive, selectDefault, selectOptions) {
        var elist_options = [];
        for (var option of selectOptions) {
            var e_option = document.createElement("option");
            e_option.appendChild(document.createTextNode(option));
            e_option.setAttribute("value", option);
            elist_options.push(e_option);
        }
        this.select.replaceChildren(...elist_options);
        this.select.selectedIndex = selectOptions.indexOf(selectActive);
    }
    getSelected() {
        return this.select.value;
    }
}

class FieldWidget extends Widget {
    constructor(msg) {
        super(msg);
        this.name = msg.shift();
        this.fieldYear = msg.shift();
        this.fieldWidthMeters = msg.shift();
        this.fieldHeightMeters = msg.shift();
        this.buttons = new Map();
        for (var i = 0, numButtons = msg.shift(); i < numButtons; i++) {
            this.buttons.set(msg.shift(), {
                x: msg.shift(),
                y: msg.shift(),
                showName: msg.shift()
            });
        }

        netTables.useFastUpdatePeriod("/SmartDashboard/" + this.name + "/");
        this.registerListener("/SmartDashboard/" + this.name + "/", () => this._render());
        this.registerListener("/FMSInfo/IsRedAlliance", () => this._render());

        this.mouseX = -2718;
        this.mouseY = -2718;
    }
    build() {
        this.canvas = document.createElement("canvas");
        this.canvas.classList.add("field");
        this.ctx = this.canvas.getContext("2d");

        this.fieldImg = new Image();
        this.fieldImg.onload = () => this._render();
        this.fieldImg.src = "images/fields/" + this.fieldYear + ".png";

        this.canvas.onmousedown = event => {
            const circleRadius = 8; // see _renderButton

            var nearestButton = null;
            var nearestButtonDistSqr = circleRadius * circleRadius;

            this.buttons.forEach(({x, y}, name) => {
                x = this.x + this._metersToPixels(x);
                y = this.y + this.height - this._metersToPixels(y);
                var distSqr = Math.pow(x - event.offsetX, 2) + Math.pow(y - event.offsetY, 2);
                if (distSqr <= nearestButtonDistSqr) {
                    nearestButton = name;
                    nearestButtonDistSqr = distSqr;
                }
            });

            if (nearestButton != null) {
                this.sendPacket(nearestButton);
            }
        };
        
        this.canvas.onmousemove = event => {
            this.mouseX = event.offsetX;
            this.mouseY = event.offsetY;
            this._render();
        };
        this.canvas.onmouseleave = event => {
            this.mouseX = -2718;
            this.mouseY = -2718;
            this._render();
        };
        new ResizeObserver(() => this._render()).observe(this.canvas);
        
        return this.canvas;
    }
    _generateBounds() {
        // Suggest width & height from field img
        this.canvas.width = this.fieldImg.width;
        this.canvas.height = this.fieldImg.height;

        // Get actual width & height and update resolution
        this.fullWidth = this.canvas.offsetWidth;
        this.fullHeight = this.canvas.offsetHeight;
        this.canvas.width = this.fullWidth;
        this.canvas.height = this.fullHeight;

        // Scale field img and center it
        var scaleX = this.fullWidth / this.fieldImg.width;
        var scaleY = this.fullHeight / this.fieldImg.height;
        var scale = Math.min(scaleX, scaleY);

        this.width = scale * this.fieldImg.width;
        this.height = scale * this.fieldImg.height;
        this.x = (this.fullWidth - this.width) / 2;
        this.y = (this.fullHeight - this.height) / 2;
    }
    _render() {
        this._generateBounds();
        this.ctx.clearRect(0, 0, this.fullWidth, this.fullHeight);

        this.ctx.save();
        this.ctx.translate(this.x, this.y);
        if (netTables.entries["/FMSInfo/IsRedAlliance"] === "true") {
            this.ctx.translate(this.width / 2, this.height / 2);
            this.ctx.rotate(Math.PI);
            this.ctx.translate(-this.width / 2, -this.height / 2);
        }
        this.ctx.drawImage(this.fieldImg, 0, 0, this.width, this.height);
        this.ctx.restore();

        this.buttons.forEach(({x, y, showName}, name) => {
            this._renderButton(showName ? name : null, this.x + this._metersToPixels(x), this.y + this.height - this._metersToPixels(y));
        });
        
        for (var entry in netTables.entries) {
            if (!entry.startsWith("/SmartDashboard/" + this.name + "/"))
                continue;
            var objName = entry.substring(("/SmartDashboard/" + this.name + "/").length);
            if (objName.startsWith("."))
                continue;
            
            var isTrajectory = objName.startsWith("[Trajectory] ");
            if (objName === "Robot") {
                this.ctx.fillStyle = "rgb(255, 0, 0)";
                this.ctx.strokeStyle = "rgb(200, 0, 0)";
            } else if (isTrajectory) {
                this.ctx.fillStyle = "rgb(255, 255, 0)";
                this.ctx.strokeStyle = "rgb(200, 200, 0)";
            } else {
                this.ctx.fillStyle = "rgb(0, 255, 0)";
                this.ctx.strokeStyle = "rgb(0, 200, 0)";
            }
            var dataArray = JSON.parse(netTables.entries[entry]);
            if (isTrajectory) {
                this._renderTrajectory(objName.substring("[Trajectory] ".length), dataArray);
            } else {
                this._renderObject(objName, dataArray);
            }
        }
    }
    _renderObject(name, dataArray) {
        this.ctx.lineWidth = 2;
        const circleRadius = 4;
        const lineRadius = 16;

        var numSubObjects = dataArray.length / 3;
        for (var i = 0; i < numSubObjects; i++) {
            var x = this.x + this._metersToPixels(dataArray[i * 3]);
            var y = this.y + this.height - this._metersToPixels(dataArray[i * 3 + 1]);
            var deg = -dataArray[i * 3 + 2];
            var ang = deg * Math.PI / 180;
            var sinValue = Math.sin(ang);
            var cosValue = Math.cos(ang);

            if (Math.pow(x - this.mouseX, 2) + Math.pow(y - this.mouseY, 2) <= Math.pow(lineRadius, 2)) {
                this.ctx.textAlign = "center";
                this.ctx.textBaseline = "bottom";
                this.ctx.fillText(name + (numSubObjects == 1 ? "" : " #" + (i + 1)), x, y - lineRadius);
            }

            this.ctx.beginPath();
            this.ctx.moveTo(x - lineRadius * cosValue, y - lineRadius * sinValue);
            this.ctx.lineTo(x + lineRadius * cosValue, y + lineRadius * sinValue);
            this._renderArrow(x + lineRadius * cosValue, y + lineRadius * sinValue, ang);
            this.ctx.stroke();

            this.ctx.beginPath();
            this.ctx.ellipse(x, y, circleRadius, circleRadius, 0, 0, Math.PI * 2);
            this.ctx.fill();
        }
    }
    _renderTrajectory(name, dataArray) {
        const hoverRadius = 16;

        this.ctx.beginPath();
        var x, y; // Saves last (x, y)
        var hovering = false;
        for (var i = 0; i < dataArray.length / 3; i++) {
            x = this.x + this._metersToPixels(dataArray[i * 3]);
            y = this.y + this.height - this._metersToPixels(dataArray[i * 3 + 1]);

            if (Math.pow(x - this.mouseX, 2) + Math.pow(y - this.mouseY, 2) <= Math.pow(hoverRadius, 2)) {
                hovering = true;
            }

            if (i == 0) {
                this.ctx.moveTo(x, y);
            } else {
                this.ctx.lineTo(x, y);
            }
        }
        var lastDeg = -dataArray[dataArray.length - 1];
        var lastAng = lastDeg * Math.PI / 180;
        this._renderArrow(x, y, lastAng);
        this.ctx.stroke();

        if (hovering) {
            this.ctx.textAlign = "center";
            this.ctx.textBaseline = "middle";
            this.ctx.fillText(name, x + hoverRadius * Math.cos(lastAng), y + hoverRadius * Math.sin(lastAng));
        }
    }
    _renderArrow(x, y, ang) {
        const arrowRadius = 8;
        const angShift = Math.PI / 4;
        
        this.ctx.moveTo(x - arrowRadius * Math.cos(ang - angShift), y - arrowRadius * Math.sin(ang - angShift));
        this.ctx.lineTo(x, y);
        this.ctx.lineTo(x - arrowRadius * Math.cos(ang + angShift), y - arrowRadius * Math.sin(ang + angShift));
    }
    _renderButton(name, x, y) {
        const circleRadius = 8; // See canvas.onmousedown
        const hoverRadius = 16;

        this.ctx.fillStyle = themeColors.bright;
        this.ctx.beginPath();
        this.ctx.arc(x, y, circleRadius, 0, Math.PI * 2);
        this.ctx.fill();

        if (name != null && Math.pow(x - this.mouseX, 2) + Math.pow(y - this.mouseY, 2) <= Math.pow(hoverRadius, 2)) {
            this.ctx.textAlign = "center";
            this.ctx.textBaseline = "bottom";
            this.ctx.fillText(name, x, y - hoverRadius);
        }
    }
    _metersToPixels(meters) {
        // Field image shouldn't be stretched, so width / fieldWidthMeters == height / fieldHeightMeters
        return meters / this.fieldWidthMeters * this.width;
    }
}

class CameraWidget extends Widget {
    static resolveURL(url) {
        // Break the url into the ip, ports, and path using RegEx
        var groups = url.match(/([^:|\/]+)(:([0-9]+)(\|([0-9]+))*)*(\/(.*))*/);
        var ip = groups[1];
        var wifiPort = groups[3];
        var tetherPort = groups[5];
        var path = groups[7];

        // Resolve the IPs in the format {##} to 10.44.88.##
        if (ip.startsWith("{")) {
            if (baseIP == "localhost") {
                ip = "localhost";
            } else if (baseIP == "172.22.11") {
                ip = robotIP;
            } else {
                ip = baseIP + "." + ip.substring(1, ip.indexOf("}"));
            }
        }

        // Select the correct port
        var port = wifiPort;
        if (tetherPort !== undefined && baseIP == "172.22.11") {
            port = tetherPort;
        }

        // Re-build the url using the new ip and port
        var output = ip;
        if (port !== undefined) {
            output += ":" + port;
        }
        if (path !== undefined) {
            output += "/" + path;
        }
        return output;
    }
    constructor(msg) {
        super(msg);
        this.ip = CameraWidget.resolveURL(msg.shift());
        this.autoRestart = msg.shift();
        var linkCount = msg.shift();
        this.link = (linkCount > 0 ? CameraWidget.resolveURL(msg.shift()) : null);
        this.altLink = (linkCount > 1 ? CameraWidget.resolveURL(msg.shift()) : null);
        this.fullIp = "http://" + this.ip;
        this.failedCount = 0;
        this.window = window;

        window.addEventListener("beforeunload", () => {
            if (this.window != window) {
                this.window.close();
            }
        });
    }
    build() {
        this.wrapper = document.createElement("div");
        this.wrapper.classList.add("camera");
        this.wrapper.title = this.ip + "\nShift+Click to pop out";

        if (this.link !== null) {
            this.wrapper.style = "cursor: pointer;";
            this.wrapper.title += "\nClick to open http://" + this.link;
            if (this.altLink !== null) {
                this.wrapper.title += "\nAlt+Click to open http://" + this.altLink;
            }
        }
        this.wrapper.onclick = (event) => {
            if (this.window != window) {
                return;
            }
            if (event.shiftKey) {
                var popup = window.open();

                var e_title = document.createElement("title");
                e_title.innerText = this.ip;
                popup.document.head.appendChild(e_title);

                var e_style = document.createElement("style");
                e_style.appendChild(document.createTextNode(`
                head, body {
                    margin: 0;
                    padding: 0;
                }

                .camera {
                    display: flex;
                    justify-content: center;
                    align-items: stretch;
                    overflow: hidden;

                    height: 100%;
                }
                .camera img {
                    max-width: 100%;
                    max-height: 100%;
                }
                .camera_img_not_loaded {
                    width: 100%;
                    height: 100%;
                    background-color: var(--theme-color-gray);
                    background-image: url("images/static.png");
                    filter: blur(5px);
                }
                `));
                popup.document.head.appendChild(e_style);

                var e_popoutMessage = document.createElement("div");
                e_popoutMessage.innerText = "Camera moved to second window";
                var e_popoutMessageWrapper = document.createElement("div");
                e_popoutMessageWrapper.appendChild(e_popoutMessage);
                e_popoutMessageWrapper.classList.add("camera_popout_message");
                var e_parent = this.wrapper.parentElement;
                e_parent.replaceChild(e_popoutMessageWrapper, this.wrapper);
                
                popup.document.body.appendChild(this.wrapper);
                
                popup.beforeUnloadCallback = () => {
                    e_parent.replaceChild(this.wrapper, e_popoutMessageWrapper);
                    this.window = window;
                };
                var e_script = document.createElement("script");
                e_script.appendChild(document.createTextNode(`
                window.addEventListener("beforeunload", () => {
                    beforeUnloadCallback();
                });
                `));
                popup.document.body.appendChild(e_script);

                this.window = popup;
                return;
            }
            if (this.link !== null) {
                if (this.altLink == null || !event.altKey) {
                    window.open("http://" + this.link);
                } else {
                    window.open("http://" + this.altLink);
                }
            }
        };

        this.loadingImg = document.createElement("div");
        this.loadingImg.classList.add("camera_img_not_loaded");
        this.loadingImg.onclick = () => {
            if (!this.autoRestart) {
                this.actualImg.src = this.fullIp + genNoCacheGETParam();
            }
        };
        this.wrapper.replaceChildren(this.loadingImg);

        if (this.autoRestart) {
            if (!this.autoRestartSetup) {
                this.autoRestartSetup = true;
                this.autoRestartLoop();
            }
        } else {
            this.autoRestartSetup = false;
            this.actualImg = this.window.document.createElement("img");
            this.actualImg.src = this.fullIp + genNoCacheGETParam();
            this.actualImg.onload = () => {
                this.wrapper.replaceChildren(this.actualImg);
            };
            this.actualImg.onerror = () => {
                this.wrapper.replaceChildren(this.loadingImg);
            };
        }

        return this.wrapper;
    }
    autoRestartLoop() {
        if (!widgets.has(this.id)) {
            return;
        }

        var loaded = false;
        var continuedLoop = false;
        var buffer = this.window.document.createElement("img");
        buffer.src = this.fullIp + genNoCacheGETParam();
        buffer.onload = () => {
            loaded = true;
            this.failedCount = 0;
            this.actualImg = buffer;
            this.wrapper.children[0].src = "";
            this.wrapper.replaceChildren(this.actualImg);
            if (!continuedLoop) {
                setTimeout(() => this.autoRestartLoop(), 5000);
            }
        };
        setTimeout(() => {
            if (!loaded) {
                continuedLoop = true;
                this.failedCount++;
                buffer.src = "";
                if (!this.autoRestart || this.failedCount >= 2) {
                    this.wrapper.replaceChildren(this.loadingImg);
                }
                if (this.autoRestart) {
                    this.autoRestartLoop();
                }
            }
        }, 5000);
    }
}

class DisplayWidget extends Widget {
    constructor(msg) {
        super(msg);
        this.value = msg.shift();
        this.size = msg.shift();
        var remaining = this.value;
        var start;
        var end;
        while ((start = remaining.indexOf("{")) != -1 && (end = remaining.indexOf("}")) != -1) {
            var name = remaining.substring(start + 1, end);
            remaining = remaining.substring(end + 1);
            this.registerListener(name, value => this.update());
        }
    }
    build() {
        this.div = document.createElement("div");
        this.div.classList.add("display");
        if (this.size == 0) {
            this.div.classList.add("display_default");
        } else if (this.size == 1) {
            this.div.classList.add("display_small");
        }
        this.pre = document.createElement("pre");
        this.div.appendChild(this.pre);
        this.update();
        return this.div;
    }
    update() {
        var newValue = "";
        var remaining = this.value;
        var start;
        var end;
        while ((start = remaining.indexOf("{")) != -1 && (end = remaining.indexOf("}")) != -1) {
            newValue += remaining.substring(0, start);
            var name = remaining.substring(start + 1, end);
            remaining = remaining.substring(end + 1);
            newValue += netTables.entries[name];
        }
        newValue += remaining;
        this.pre.textContent = newValue;
    }
}

class ButtonWidget extends Widget {
    constructor(msg) {
        super(msg);
        this.name = msg.shift();
        this.clickId = 0;
        this.registerListener("/Dashboard/button_" + this.id + "/clickId", value => {
            value = parseInt(value);
            if (value > this.clickId) {
                this.clickId = value;
                this.btn.classList.add("button_clickEffect");
                this.btn.offsetWidth; // Re-calculates CSS, causing the transition to apply
                this.btn.classList.remove("button_clickEffect");
            }
        });
    }
    build() {
        this.btn = document.createElement("text");
        this.btn.classList.add("button");
        this.btn.innerText = this.name;
        this.btn.onclick = () => {
            if (netTables.isPacketProtocolConnected()) {
                this.sendPacket();
            } else {
                netTables.setTopicValue("/SmartDashboard/" + this.name + "/running", NT4_TYPESTR.BOOL, true);
            }
        };
        return this.btn;
    }
}

class SwitchWidget extends AbstractSelectionWidget {
    constructor(msg) {
        super("switch", msg);
    }
    buildInteractable() {
        this.label = document.createElement("label");
        this.input = document.createElement("input");
        this.span = document.createElement("span");

        var id = "switch_" + htmlIdEncode(this.path);
        this.input.setAttribute("id", id);
        this.input.setAttribute("type", "checkbox");
        this.label.setAttribute("for", id);
        this.label.replaceChildren(this.input, this.span);

        this.input.onchange = () => {
            netTables.setTopicValue(this.path + "/selected", NT4_TYPESTR.STR, "" + this.input.checked);
        };
        this.update();

        return this.label;
    }
    updateInteractable(selectActive, selectDefault, selectOptions) {
        if (selectActive === "true") {
            this.input.checked = true;
        } else if (selectActive === "false") {
            this.input.checked = false;
        } else {
            this.input.checked = (selectDefault === "true");
        }
    }
    getSelected() {
        return this.input.checked ? "true" : "false";
    }
}

class GraphWidget extends Widget {
    constructor(msg) {
        super(msg);
        this.name = msg.shift();
        this.path = msg.shift();
    }
    build() {
        this.canvas = document.createElement("canvas");
        this.graph = Graph.forCanvas(this.canvas);
        var render = this.graph.render.bind(this.graph);
        this.graph.render = () => {
            render();
            var ctx = this.graph.ctx;
            ctx.fillStyle = "black";
            ctx.globalAlpha = 0.5;
            var prevFont = ctx.font;
            ctx.font = "bold 50px monospace";
            ctx.textAlign = "center";
            ctx.textBaseline = "middle";
            ctx.fillText(this.name, this.canvas.width / 2, this.canvas.height / 2);
            ctx.font = prevFont;
            ctx.globalAlpha = 1;
        };
        netTables.registerGraph(this.path, this.graph);
        netTables.useFastUpdatePeriod(this.path);
        return this.canvas;
    }
    cleanup() {
        this.graph.stop();
    }
}

class CheckSelectionsWidget extends Widget {
    constructor(msg) {
        super(msg);
        this.name = msg.shift();
        this.selections = [];
        for (var i = 0, num = msg.shift(); i < num; i++) {
            var widget = widgets.get(msg.shift());
            if (widget === undefined) {
                throw new Error("Could not find widget! Make sure the CheckSelectionsWidget is after all of the referenced widgets");
            }
            this.selections.push(widget);
        }
    }
    build() {
        this.btn = document.createElement("text");
        this.btn.classList.add("button");
        this.btn.innerText = this.name;
        this.btn.onclick = () => {
            this.sendPacket(...this.selections.map(selection => selection.getSelected()));
        };
        return this.btn;
    }
    handlePacket(msg) {
        alert(msg.shift() ? "Settings confirmed!" : "Desync detected! Try reloading!");
    }
}

class SliderWidget extends Widget {
    constructor(msg) {
        super(msg);
        this.name = msg.shift();
        this.defaultValue = msg.shift();
        this.min = msg.shift();
        this.max = msg.shift();
        this.value = this.defaultValue;
    }
    build() {
        this.div = document.createElement("div");
        this.div.classList.add("abstract_selection"); // Re-uses the label css
        this.div.classList.add("slider");
        this.div.appendChild(document.createTextNode(this.name + ":\u00A0"));
        
        this.input = document.createElement("input");
        this.input.setAttribute("type", "range");
        this.input.setAttribute("min", 0);
        this.input.setAttribute("max", 1000);
        this.input.value = (this.defaultValue - this.min) / (this.max - this.min) * 1000;
        this.input.oninput = () => {
            this.value = this.input.value / 1000 * (this.max - this.min) + this.min;
            this.text.innerText = this.value.toFixed(3);
        };
        this.input.onchange = () => {
            netTables.setTopicValue("/Dashboard/slider_" + this.id + "/value", NT4_TYPESTR.FLOAT_64, this.value);
        };
        this.div.appendChild(this.input);

        this.text = document.createElement("text");
        this.text.innerText = this.defaultValue.toFixed(3);
        this.div.appendChild(this.text);

        return this.div;
    }
}

class ConnectionIndicatorWidget extends Widget {
    static TYPE_IP = 0;
    static TYPE_NT_HEARTBEAT = 1;
    static TYPE_NT_BOOLEAN = 2;
    static CHECK_CONNECTION_LOOP_INTERVAL = -1;
    static CHECK_CONNECTION_REQUESTS = [];
    constructor(msg) {
        super(msg);
        this.name = msg.shift();
        this.type = msg.shift();
        if (this.type === ConnectionIndicatorWidget.TYPE_IP) {
            this.ip = CameraWidget.resolveURL(msg.shift());
            this.fullIp = "http://" + this.ip;
            this.failedCount = 0;
        } else {
            this.ntPath = msg.shift();
        }
    }
    build() {
        this.text = document.createElement("text");
        this.text.classList.add("connection_indicator");
        this.text.appendChild(document.createTextNode(this.name));

        // Create a loop that checks the connections of all of the ConnectionIndicatorWidgets if it hasn't been created by another one already
        if (this.ip !== undefined && ConnectionIndicatorWidget.CHECK_CONNECTION_LOOP_INTERVAL == -1) {
            ConnectionIndicatorWidget.CHECK_CONNECTION_LOOP_INTERVAL = setInterval(() => {
                var checkConnWidgets = [...widgets.values()].filter(widget => widget instanceof ConnectionIndicatorWidget);
                if (checkConnWidgets.length == 0) {
                    clearInterval(ConnectionIndicatorWidget.CHECK_CONNECTION_LOOP_INTERVAL);
                } else if (ConnectionIndicatorWidget.CHECK_CONNECTION_REQUESTS.length > 0) {
                    ConnectionIndicatorWidget.CHECK_CONNECTION_REQUESTS.shift()();
                }
            }, 1000);
        }
        this.checkConnectionLoop();

        return this.text;
    }
    checkConnectionLoop() {
        if (!widgets.has(this.id)) {
            return;
        }

        [
            this.checkConnectionsLoop_TYPE_IP,
            this.checkConnectionsLoop_TYPE_NT_HEARTBEAT,
            this.checkConnectionsLoop_TYPE_NT_BOOLEAN
        ][this.type].bind(this)();
    }
    checkConnectionsLoop_TYPE_IP() {
        // Use AJAX to ping the target
        // no-cors mode allows CORS-affected urls to succeed
        ConnectionIndicatorWidget.CHECK_CONNECTION_REQUESTS.push(() => {
            fetch(this.fullIp + genNoCacheGETParam(), {signal: AbortSignal.timeout(1000), mode: "no-cors"})
                    .then(() => {
                        this.failedCount = 0;
                        this.text.classList.add("connection_indicator_connected");
                        this.checkConnectionLoop();
                    })
                    .catch(() => {
                        this.failedCount++;
                        if (this.failedCount == 2) {
                            this.text.classList.remove("connection_indicator_connected");
                        }
                        this.checkConnectionLoop();
                    });
        });
    }
    checkConnectionsLoop_TYPE_NT_HEARTBEAT() {
        var newValue = netTables.entries[this.ntPath];
        if (this.prevNTValue !== newValue) {
            this.lastNTUpdate = Date.now();
            this.text.classList.add("connection_indicator_connected");
        } else if (Date.now() - this.lastNTUpdate > 1000) {
            this.text.classList.remove("connection_indicator_connected");
        }
        this.prevNTValue = newValue;

        setTimeout(() => this.checkConnectionLoop(), 100);
    }
    checkConnectionsLoop_TYPE_NT_BOOLEAN() {
        var value = (netTables.entries[this.ntPath] === "true");
        if (value !== this.text.classList.contains("connection_indicator_connected")) {
            if (value) {
                this.text.classList.add("connection_indicator_connected");
            } else {
                this.text.classList.remove("connection_indicator_connected");
            }
        }

        setTimeout(() => this.checkConnectionLoop(), 100);
    }
}

class TabsWidget extends Widget {
    constructor(msg) {
        super(msg);
        this.tabs = [];
        for (var i = 0, num = msg.shift(); i < num; i++) {
            this.tabs.push({name: msg.shift(), widget: new (widgetNames[msg.shift()])(msg)});
        }
    }
    build() {
        var div = document.createElement("div");
        div.classList.add("tabs_widget");
        div.classList.add(...GroupWidget.GENERIC_CONTAINER);
        
        var e_selector = document.createElement("div");
        e_selector.classList.add("tabs_widget_selector");
        e_selector.classList.add("size_locked");

        var e_content = document.createElement("div");
        e_content.classList.add("tabs_widget_content");
        e_content.classList.add(...GroupWidget.GENERIC_CONTAINER);

        div.replaceChildren(e_selector, e_content);
        
        for (let tab of this.tabs) {
            let e_name = document.createElement("text");
            e_name.textContent = tab.name;
            let e_tabContent = document.createElement("div");
            e_tabContent.classList.add(...GroupWidget.GENERIC_CONTAINER);
            
            e_tabContent.appendChild(tab.widget.build());
            e_name.onclick = () => {
                for (var otherTab of e_selector.children) {
                    otherTab.classList.remove("tabs_widget_selected");
                }
                for (var otherTab of e_content.children) {
                    otherTab.classList.remove("tabs_widget_selected");
                }
                e_name.classList.add("tabs_widget_selected");
                e_tabContent.classList.add("tabs_widget_selected");
            };

            if (e_selector.children.length == 0) {
                e_name.classList.add("tabs_widget_selected");
                e_tabContent.classList.add("tabs_widget_selected");
            }

            e_selector.appendChild(e_name);
            e_content.appendChild(e_tabContent);
        }
        return div;
    }
}

class SpacerWidget extends Widget {
    constructor(msg) {
        super(msg);
    }
    build() {
        var div = document.createElement("div");
        div.classList.add("spacer");
        return div;
    }
}

class ColorRange {
    constructor(msg) {
        this.id = msg.shift();
        this.hueMin = msg.shift();
        this.hueMax = msg.shift();
        this.satMin = msg.shift();
        this.satMax = msg.shift();
        this.valueMin = msg.shift();
        this.valueMax = msg.shift();
        this.signal = false;
    }
    isInRange(hsv) {
        var hueInRange = false;
        if (this.hueMin <= this.hueMax) {
            hueInRange = (this.hueMin <= hsv[0] && hsv[0] <= this.hueMax);
        } else {
            hueInRange = (this.hueMin <= hsv[0] || hsv[0] <= this.hueMax);
        }
        return hueInRange && this.satMin <= hsv[1] && hsv[1] <= this.satMax && this.valueMin <= hsv[2] && hsv[2] <= this.valueMax;
    }
}
class CameraSignalWidget extends Widget {
    constructor(msg) {
        super(msg);
        this.path = msg.shift();
        this.cameraIndex = msg.shift();
        this.crop = msg.shift();
        this.matchingPixelPercent = msg.shift();
        this.colors = [];
        for (var i = 0, numColors = msg.shift(); i < numColors; i++) {
            this.colors.push(new ColorRange(msg));
        }
        this.forcedOff = false;
    }
    build() {
        this.div = document.createElement("div");
        this.div.classList.add("camera");

        var video = document.createElement("video");
        video.setAttribute("hidden", "true");
        this.div.appendChild(video);

        var frame = document.createElement("canvas");
        frame.setAttribute("hidden", "true");
        frame.getContext("2d", {willReadFrequently: true});
        this.div.appendChild(frame);

        var output = document.createElement("canvas");
        var ctx = output.getContext("2d");
        output.setAttribute("title", "Camera #" + this.cameraIndex + "\nClick to force off");
        output.setAttribute("style", "cursor: pointer;");
        output.onclick = () => {
            this.forcedOff = !this.forcedOff;
            if (this.forcedOff) {
                for (var i = 0; i < this.colors.length; i++) {
                    this.colors[i].signal = false;
                    netTables.setTopicValue(this.path + "/" + i, NT4_TYPESTR.BOOL, false);
                }
                output.setAttribute("title", "Camera #" + this.cameraIndex + "\nClick to re-enable");
            } else {
                output.setAttribute("title", "Camera #" + this.cameraIndex + "\nClick to force off");
            }
        };
        this.div.appendChild(output);

        var data = new ImageData(frame);

        var streaming = false;
        video.addEventListener("canplay", event => {
            if (streaming) {
                return;
            }
            
            var width = video.videoWidth;
            var height = video.videoHeight;
            frame.setAttribute("width", width);
            frame.setAttribute("height", height);
            frame.width = width;
            frame.height = height;
            
            output.width = width;
            output.height = height;
            
            streaming = true;
        }, false);

        navigator.mediaDevices.enumerateDevices().then(devices => {
            var videoDevices = [];
            for (var device of devices) {
                if (device.kind == "videoinput") {
                    videoDevices.push(device.deviceId);
                }
            }
            
            navigator.mediaDevices.getUserMedia({video:{deviceId:{exact:videoDevices[this.cameraIndex]}}, audio:false}).then(stream => {
                this.stream = stream;
                video.srcObject = stream;
                video.play();
            }).catch(e => console.error(e));
        });

        var intervalId = setInterval(() => {
            if (!streaming) {
                return;
            }
            if (!widgets.has(this.id)) {
                clearInterval(intervalId);
                return;
            }

            data.poll(video);
            var counts = [];
            for (var color of this.colors) {
                counts.push(0);
            }
            var xStart = (data.getWidth() - data.getWidth() * (1 - this.crop)) / 2;
            var yStart = (data.getHeight() - data.getHeight() * (1 - this.crop)) / 2;
            var xEnd = data.getWidth() - xStart;
            var yEnd = data.getHeight() - yStart;
            for (var x = 0; x < data.getWidth(); x++) {
                for (var y = 0; y < data.getHeight(); y++) {
                    var hsv = data.getPixelHSV(x, y);
                    var matched = false;
                    if (xStart <= x && x <= xEnd && yStart <= y && y <= yEnd) {
                        for (var i = 0; i < this.colors.length; i++) {
                            if (this.colors[i].isInRange(hsv)) {
                                counts[i]++;
                                matched = true;
                            }
                        }
                    }
                    hsv[1] = (matched ? (this.forcedOff ? 0.5 : 1) : 0);
                    data.setPixelHSV(x, y, hsv);
                }
            }
            data.write(output);

            var fontSize = Math.floor(data.getWidth() / 10);
            ctx.textAlign = "left";
            ctx.textBaseline = "top";
            ctx.font = fontSize + "px helvetica";
            ctx.fillStyle = (this.forcedOff ? "#AAA" : "#FFF");

            var numSignals = 0;
            for (var i = 0; i < this.colors.length; i++) {
                var newSignal = (counts[i] / ((xEnd - xStart) * (yEnd - yStart)) > this.matchingPixelPercent);

                if (newSignal) {
                    ctx.fillText(this.colors[i].id, 10, 10 + numSignals * fontSize);
                    numSignals++;
                }

                if (!this.forcedOff && this.colors[i].signal != newSignal) {
                    netTables.setTopicValue(this.path + "/" + i, NT4_TYPESTR.BOOL, newSignal);
                    this.colors[i].signal = newSignal;
                }
            }
        }, 16);

        return this.div;
    }
    cleanup() {
        if (this.stream) {
            this.stream.getTracks().forEach(track => track.stop());
        }
    }
}

class TextFieldWidget extends Widget {
    constructor(msg) {
        super(msg);
        this.name = (msg.shift() ? msg.shift() : null);
        this.placeholder = (msg.shift() ? msg.shift() : null);
        this.initialValue = msg.shift();
        this.registerListener("/Dashboard/text_field_" + this.id + "/value", value => this.field.value = value);
    }
    build() {
        var div = document.createElement("div");
        div.classList.add("abstract_selection"); // Re-uses the label css
        div.classList.add("text_field");

        if (this.name != null) {
            div.appendChild(document.createTextNode(this.name + ":\u00A0"));
        }

        this.field = document.createElement("input");
        if (this.placeholder != null) {
            this.field.setAttribute("placeholder", this.placeholder);
        }
        this.field.value = this.initialValue;
        this.field.oninput = () => {
            netTables.setTopicValue("/Dashboard/text_field_" + this.id + "/value", NT4_TYPESTR.STR, this.field.value, true);
        };
        div.appendChild(this.field);

        return div;
    }
    handlePacket(msg) {
        this.field.value = msg.shift();
        this.field.oninput();
    }
}

var widgetNames = {
    group: GroupWidget,
    dropdown: DropdownWidget,
    field: FieldWidget,
    camera: CameraWidget,
    display: DisplayWidget,
    button: ButtonWidget,
    switch: SwitchWidget,
    graph: GraphWidget,
    check_selections: CheckSelectionsWidget,
    slider: SliderWidget,
    connection_indicator: ConnectionIndicatorWidget,
    tabs: TabsWidget,
    spacer: SpacerWidget,
    camera_signal: CameraSignalWidget,
    text_field: TextFieldWidget
};

var rootWidget;
var widgets = new Map();

var e_widgets = document.getElementById("tab_widgets");
function updateWidgets(rawMsg) {
    widgets.forEach((widget, id) => widget.cleanup());
    widgets.clear();
    var msg = msgpack.deserialize(rawMsg, {multiple: true});
    rootWidget = new (widgetNames[msg.shift()])(msg);
    e_widgets.replaceChildren(rootWidget.build());
}