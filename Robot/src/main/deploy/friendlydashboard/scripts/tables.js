var favorites = [];
if (localStorage.favorites) {
    favorites = JSON.parse(localStorage.favorites);
}
function favBoxChanged(event) {
    var key = event.target.parentElement.parentElement.children[1].textContent;
    if (event.target.checked) {
        favorites.push(key);
        localStorage.favorites = JSON.stringify(favorites);
        addTableRow(e_tabTableFavContent, key, netTables.entries[key]);
    } else {
        var i = favorites.indexOf(key);
        if (i != -1) {
            favorites.splice(i, 1);
            localStorage.favorites = JSON.stringify(favorites);
            for (var row of [...e_tabTableAllContent.children]) {
                if (key == row.children[1].textContent) {
                    row.children[0].children[0].checked = false;
                    break;
                }
            }
            removeTableRow(e_tabTableFavContent, key);
        }
    }
}
function addTableRow(tableBody, key, value) {
    function tableData(element) {
        var data = document.createElement("td");
        data.appendChild(element);
        return data;
    }

    var row = document.createElement("tr");
    var favBox = document.createElement("input");
    favBox.setAttribute("type", "checkbox");
    favBox.setAttribute("onchange", "favBoxChanged(event)");
    if (favorites.includes(key))
        favBox.setAttribute("checked", "checked");
    row.appendChild(tableData(favBox));
    row.appendChild(tableData(document.createTextNode(key)));
    var e_value = document.createElement("text");
    e_value.appendChild(document.createTextNode(value));
    row.appendChild(tableData(e_value));

    for (var entry of tableBody.children) {
        if (entry.children[1].textContent.localeCompare(key) > 0) {
            tableBody.insertBefore(row, entry);
            return;
        }
    }
    tableBody.appendChild(row);
}
function removeTableRow(tableBody, key) {
    for (var row of [...tableBody.children]) {
        if (key == row.children[1].textContent) {
            row.remove();
            return true;
        }
    }
    return false;
}
function setTableRow(tableBody, key, value) {
    var selection = window.getSelection();
    var selectionValid = (selection.toString().length > 0);

    for (var row of [...tableBody.children]) {
        if (key == row.children[1].textContent) {
            if (!selectionValid || !selection.containsNode(row, true)) {
                row.children[2].children[0].replaceChildren(document.createTextNode(value));
            }
            return true;
        }
    }
    return false;
}
function addTableRowDataElement(tableBody, key, element) {
    for (var row of [...tableBody.children]) {
        if (key == row.children[1].textContent) {
            row.children[2].appendChild(element);
            return true;
        }
    }
    return false;
}


class Graph {
    static graphs = new WeakMap();
    static forCanvas(canvas) {
        var graph = Graph.graphs.get(canvas);
        if (graph) {
            return graph;
        }
        graph = new Graph(canvas);
        Graph.graphs.set(canvas, graph);
        return graph;
    }
    constructor(canvas) {
        this.canvas = canvas;
        this.ctx = canvas.getContext("2d");
        this.values = [];
        this.domainEnd = getTime();
        this.domainLen = 10000;
        this.domainEndLimit = this.domainEnd;
        this.min = null;
        this.max = null;
        this.stopped = false;
        
        new ResizeObserver(() => this.render()).observe(canvas);
        
        this.mouseX = -2718;
        this.mouseY = -2718;
        canvas.onmousemove = (event) => {
            this.mouseX = event.offsetX;
            this.mouseY = event.offsetY;
        };
        canvas.onmouseleave = (event) => {
            this.mouseX = -2718;
            this.mouseY = -2718;
        };

        canvas.onwheel = (event) => {
            event.preventDefault();
            if (event.ctrlKey) {
                // 100 is just a generic speed scalar, unrelated to percent
                var percentDiff = (event.deltaY - event.deltaX) / 100;
                this.domainLen *= (1 + Math.max(-0.5, Math.min(0.5, percentDiff)));
                this.domainLen = Math.max(1, this.domainLen);
            } else {
                var time = getTime();
                this.domainEndLimit = time;
                this.domainEnd = Math.min(this.domainEnd + (event.deltaX + event.deltaY) * this.domainLen / canvas.width, time);
            }
        };

        var dragging = false;
        canvas.addEventListener("mousedown", (event) => {
            if (event.button == 0) {
                dragging = true;
            }
        });
        document.body.addEventListener("mousemove", (event) => {
            if (!(event.buttons & 0b1)) {
                dragging = false;
            }
            if (!dragging) {
                return;
            }
            event.preventDefault();
            if (event.ctrlKey) {
                var offsetX = event.clientX - canvas.getBoundingClientRect().left;
                if (canvas.width - offsetX <= 2) {
                    return;
                }
                this.domainLen += event.movementX * this.domainLen / (canvas.width - offsetX);
                this.domainLen = Math.max(1, this.domainLen);
            } else {
                var time = getTime();
                this.domainEndLimit = time;
                this.domainEnd = Math.min(this.domainEnd - event.movementX * this.domainLen / canvas.width, time);
            }
        });

        var render = () => this.render();
        var isStopped = () => this.stopped;
        requestAnimationFrame(function renderLoop() {
            if (isStopped()) {
                return;
            }
            render();
            requestAnimationFrame(renderLoop);
        });
    }
    addValue(value, time = getTime()) {
        if (value !== null) {
            if (this.min === null) {
                this.min = value - 0.00001;
                this.max = value + 0.00001;
            } else {
                this.min = Math.min(this.min, value);
                this.max = Math.max(this.max, value);
            }
        }
        if (this.values.length == 0 || this.domainEnd >= this.domainEndLimit) {
            this.domainEnd = time;
            this.domainEndLimit = time;
        }
        // Search from the end to the start as the value is most likely near the end
        for (var i = this.values.length; i > 0 && time < this.values[i - 1].time; i--);
        this.values.splice(i, 0, {time: time, value: value});
    }
    stop() {
        this.stopped = true;
    }
    render() {
        this.canvas.width = this.canvas.clientWidth;
        this.canvas.height = this.canvas.clientHeight;
        if (this.canvas.width <= 0 || this.canvas.height <= 0) {
            return;
        }
        
        this.ctx.fillStyle = "white";
        this.ctx.fillRect(0, 0, this.canvas.width, this.canvas.height);
        
        if (this.values.length == 0) {
            return;
        }

        if (this.domainEnd >= this.domainEndLimit) {
            var time = getTime();
            this.domainEnd = time;
            this.domainEndLimit = time;
        }
        
        var domainEnd = this.domainEnd;
        var domainStart = domainEnd - this.domainLen;
        var rangeStart = this.min;
        var rangeEnd = this.max;
        
        // Render grid
        var domainGridSize = this.calcGridSize(domainEnd - domainStart);
        var rangeGridSize = this.calcGridSize(rangeEnd - rangeStart);
        var subDivisions = 5;
        var domainSubGridSize = domainGridSize / subDivisions;
        var rangeSubGridSize = rangeGridSize / subDivisions;

        // Render grid: main
        this.ctx.strokeStyle = getComputedStyle(this.canvas).getPropertyValue("--theme-color-mid");
        for (var time = domainStart - domainStart % domainGridSize; time <= domainEnd; time += domainGridSize) {
            this.ctx.lineWidth = (Math.abs(time) < 0.00001 ? 4 : 1);
            var x = (time - domainStart) / (domainEnd - domainStart) * this.canvas.width;
            this.ctx.beginPath();
            this.ctx.moveTo(x, 0);
            this.ctx.lineTo(x, this.canvas.height);
            this.ctx.stroke();
        }
        for (var value = rangeStart - rangeStart % rangeGridSize; value <= rangeEnd; value += rangeGridSize) {
            this.ctx.lineWidth = (Math.abs(value) < 0.00001 ? 4 : 1);
            var y = (1 - (value - rangeStart) / (rangeEnd - rangeStart)) * this.canvas.height;
            this.ctx.beginPath();
            this.ctx.moveTo(0, y);
            this.ctx.lineTo(this.canvas.width, y);
            this.ctx.stroke();
        }

        // Render grid: sub
        this.ctx.lineWidth = 1;
        this.ctx.globalAlpha = 0.25;
        var i = 0;
        for (var time = domainStart - domainStart % domainGridSize - domainGridSize; time <= domainEnd; time += domainSubGridSize) {
            if (i++ % subDivisions == 0) {
                continue;
            }
            var x = (time - domainStart) / (domainEnd - domainStart) * this.canvas.width;
            this.ctx.beginPath();
            this.ctx.moveTo(x, 0);
            this.ctx.lineTo(x, this.canvas.height);
            this.ctx.stroke();
        }
        i = 0;
        for (var value = rangeStart - rangeStart % rangeGridSize - rangeGridSize; value <= rangeEnd; value += rangeSubGridSize) {
            if (i++ % subDivisions == 0) {
                continue;
            }
            var y = (1 - (value - rangeStart) / (rangeEnd - rangeStart)) * this.canvas.height;
            this.ctx.beginPath();
            this.ctx.moveTo(0, y);
            this.ctx.lineTo(this.canvas.width, y);
            this.ctx.stroke();
        }
        this.ctx.globalAlpha = 1;

        // Render line
        this.ctx.strokeStyle = "black";
        this.ctx.lineWidth = 4;
        this.ctx.beginPath();
        var y;
        for (var i = 0; i < this.values.length; i++) {
            var value = this.values[i];
            var prevY = y;
            var x = (value.time - domainStart) / (domainEnd - domainStart) * this.canvas.width;

            if (value.value === null) {
                if (prevY === undefined) {
                    continue;
                }
                this.ctx.lineTo(x, prevY);
                this.ctx.stroke();
                y = undefined;
                prevY = undefined;
                this.ctx.beginPath();
                continue;
            }
            
            y = (1 - (value.value - rangeStart) / (rangeEnd - rangeStart)) * this.canvas.height;
            if (i == 0) {
                this.ctx.moveTo(x, y);
            } else {
                this.ctx.lineTo(x, prevY);
                this.ctx.lineTo(x, y);
            }
        }
        if (y !== undefined) {
            this.ctx.lineTo(this.canvas.width, y);
        }
        this.ctx.stroke();

        // Render grid labels
        this.ctx.fillStyle = "black";
        this.ctx.textAlign = "left";
        this.ctx.textBaseline = "top";
        for (var time = domainStart - domainStart % domainGridSize; time <= domainEnd; time += domainGridSize) {
            this.ctx.lineWidth = (Math.abs(time) < 0.00001 ? 4 : 1);
            var x = (time - domainStart) / (domainEnd - domainStart) * this.canvas.width;
            this.ctx.save();
            this.ctx.translate(x + 1, this.canvas.height - 1);
            this.ctx.rotate(-Math.PI / 2);
            this.ctx.fillText((time / 1000).toLocaleString(undefined, {maximumFractionDigits: 5}), 0, 0);
            this.ctx.restore();
        }
        this.ctx.textBaseline = "bottom";
        for (var value = rangeStart - rangeStart % rangeGridSize; value <= rangeEnd; value += rangeGridSize) {
            this.ctx.lineWidth = (Math.abs(value) < 0.00001 ? 4 : 1);
            var y = (1 - (value - rangeStart) / (rangeEnd - rangeStart)) * this.canvas.height;
            this.ctx.fillText(value.toLocaleString(undefined, {maximumFractionDigits: 5}), 1, y);
        }

        // Render hovered value
        if (this.mouseX >= 0) {
            var hoveredTime = this.mouseX / this.canvas.width * (domainEnd - domainStart) + domainStart;
            var hoveredValue = null;
            for (var value of this.values) {
                if (hoveredTime >= value.time) {
                    hoveredValue = value.value;
                } else {
                    break;
                }
            }
            if (hoveredValue !== null) {
                var y = (1 - (hoveredValue - rangeStart) / (rangeEnd - rangeStart)) * this.canvas.height;
                var abovePoint = (y > this.canvas.height - 25);
                var leftOfPoint = (this.mouseX > this.canvas.width - 200);
                var text = "(" + (hoveredTime / 1000.0).toLocaleString(undefined, {maximumFractionDigits: 5}) +
                        ", " + hoveredValue.toLocaleString(undefined, {maximumFractionDigits: 5}) + ")";

                // Text background
                var prevFont = this.ctx.font;
                this.ctx.font = "15px monospace";
                this.ctx.fillStyle = "black";
                this.ctx.globalAlpha = 0.5;
                var textWidth = this.ctx.measureText(text).width;
                this.ctx.fillRect(this.mouseX + (leftOfPoint ? -(textWidth + 6) : 2), y + (abovePoint ? -21 : 2), textWidth + 4, 17);
                this.ctx.globalAlpha = 1;

                // Point
                this.ctx.fillStyle = getComputedStyle(this.canvas).getPropertyValue("--theme-color-bright");
                this.ctx.beginPath();
                this.ctx.ellipse(this.mouseX, y, 4, 4, 0, 0, Math.PI * 2);
                this.ctx.fill();
                
                // Text
                this.ctx.textAlign = leftOfPoint ? "right" : "left";
                this.ctx.textBaseline = abovePoint ? "bottom" : "top";
                this.ctx.fillText(text, this.mouseX + (leftOfPoint ? -1 : 1) * 4, y + (abovePoint ? -1 : 1) * 4);
                this.ctx.font = prevFont;
            }
        }
    }
    // From https://stackoverflow.com/a/545960
    calcGridSize(range) {
        var approxGridSize = range / 5;
        var mag = Math.pow(10, Math.floor(Math.log10(approxGridSize)));
        var gridSize = Math.floor(approxGridSize / mag + 0.5);
        if (gridSize > 5) {
            gridSize = 10;
        } else if (gridSize > 2) {
            gridSize = 5;
        } else if (gridSize > 1) {
            gridSize = 2;
        }
        return gridSize * mag;
    }
}


var e_contextMenu = document.getElementById("context_menu");
function openContextMenu(event, options, callback) {
    if (event.shiftKey) {
        return;
    }
    event.preventDefault();
    var e_options = [];
    for (let option of options) {
        let e_option = document.createElement("text");
        e_option.textContent = option;
        e_option.onclick = () => callback(option);
        e_options.push(e_option);
    }
    e_contextMenu.replaceChildren(...e_options);
    e_contextMenu.style.top = event.clientY + "px";
    e_contextMenu.style.left = event.clientX + "px";
    e_contextMenu.removeAttribute("hidden");
}
e_tabTable.oncontextmenu = (event) => {
    var target = event.target;
    if (target.parentElement.tagName.toLowerCase() == "td") {
        target = event.target.parentElement;
    }
    if (target.tagName.toLowerCase() == "td") {
        var name = target.parentElement.children[1].textContent;
        var e_value = target.parentElement.children[2];
        var options = ["Set Update Period"];
        if (netTables.connected) {
            options.unshift("Edit");
        }
        if (["boolean", "int", "float", "double"].includes(netTables.topics[name].type)) {
            options.push("Graph");
        }
        openContextMenu(event, options, option => {
            switch (option) {
                case "Edit":
                    if (name.startsWith("/Dashboard/")) {
                        if (!confirm("Editing '/Dashboard/' values could break the dashboard! Only modify if you know what you're doing. Are you sure?"))
                            break;
                    }
                    var value = prompt("Enter new value for '" + name + "':", netTables.entries[name]);
                    if (value != null) {
                        function toBoolean(value) {
                            if (value.toLowerCase() == "true") {
                                return true;
                            } else if (value.toLowerCase() == "false") {
                                return false;
                            } else {
                                return null;
                            }
                        }
                        function toInt(value) {
                            value = parseInt(value);
                            return (isNaN(value) ? null : value);
                        }
                        function toFloat(value) {
                            value = parseFloat(value);
                            return (isNaN(value) ? null : value);
                        }
                        function toString(value) {
                            return value;
                        }
                        function toJSON(value) {
                            try {
                                JSON.parse(value);
                                return value;
                            } catch (e) {
                                return null;
                            }
                        }
                        function toArray(value, parser) {
                            try {
                                value = JSON.parse(value);
                            } catch (e) {
                                return null;
                            }
                            if (!(value instanceof Array)) {
                                return null;
                            }
                            for (var i = 0; i < value.length; i++) {
                                var element = value[i].toString();
                                element = parser(element);
                                if (element == null) {
                                    return null;
                                }
                                value[i] = element;
                            }
                            return value;
                        }
                        const toTypeMap = {
                            "boolean": toBoolean,
                            "int": toInt,
                            "float": toFloat,
                            "double": toFloat,
                            "string": toString,
                            "json": toJSON,
                            "boolean[]": value => toArray(value, toBoolean),
                            "int[]": value => toArray(value, toInt),
                            "float[]": value => toArray(value, toFloat),
                            "double[]": value => toArray(value, toFloat),
                            "string[]": value => toArray(value, toString)
                        };

                        var type = netTables.topics[name].type;
                        var toType = toTypeMap[type];
                        if (toType) {
                            value = toType(value);
                            if (value == null) {
                                alert("Invalid value for type '" + type + "'");
                            } else {
                                netTables.setTopicValue(name, type, value);
                            }
                        } else {
                            alert("Cannot modify unsupported type '" + type + "'");
                        }
                    }
                    break;
                case "Set Update Period":
                    var period = prompt("Enter update period: (ms)", netTables.fastUpdatePeriod);
                    if (period != null) {
                        period = Math.max(1, Math.min(netTables.updatePeriod, period));
                        netTables.useCustomUpdatePeriod(name, period, true);
                    }
                    break;
                case "Graph":
                    var canvas = e_value.getElementsByClassName("graph")[0];
                    if (canvas) {
                        canvas.remove();
                        var graph = Graph.forCanvas(canvas);
                        graph.stop();
                        netTables.unregisterGraph(name, graph);
                    } else {
                        canvas = document.createElement("canvas");
                        canvas.classList.add("graph");
                        e_value.appendChild(canvas);
                        var graph = Graph.forCanvas(canvas);
                        if (netTables.topics[name].type === "boolean") {
                            graph.min = 0;
                            graph.max = 1;
                            graph.addValue(netTables.entries[name] == "true" ? 1 : 0);
                        } else {
                            graph.addValue(parseFloat(netTables.entries[name]));
                        }
                        var location = e_tabTableAllContent.contains(target) ?
                                NetworkTablesHandler.GRAPH_LOCATION_TABLE_ALL :
                                NetworkTablesHandler.GRAPH_LOCATION_TABLE_FAV;
                        netTables.registerGraph(name, graph, location);
                        netTables.useFastUpdatePeriod(name);
                    }
                    break;
            }
        });
    }
};
document.onclick = document.oncontextmenu = (event) => {
    if (!event.defaultPrevented) { // If something didn't show a new context menu
        e_contextMenu.setAttribute("hidden", "true");
    }
};