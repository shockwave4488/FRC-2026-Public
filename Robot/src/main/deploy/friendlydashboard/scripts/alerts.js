var e_alerts = document.getElementById("alerts");
function addAlert(type, msg) {
    var e_alert = getAlert(type, msg);
    if (e_alert != null) {
        var newCount = parseInt(e_alert.getAttribute("count")) + 1;
        e_alert.setAttribute("count", newCount);
        e_alert.children[1].innerText = " x" + newCount;
        return;
    }

    e_alert = document.createElement("div");
    e_alert.classList.add("alert_" + type);
    e_alert.classList.add("alert_new");
    e_alert.setAttribute("count", "1");

    var e_alertMsg = document.createElement("text");
    e_alertMsg.innerText = msg;
    e_alert.appendChild(e_alertMsg);

    var e_alertCount = document.createElement("text");
    e_alert.appendChild(e_alertCount);

    e_alerts.appendChild(e_alert);
    e_alert.offsetWidth; // Re-calculates CSS, causing the transition to apply
    e_alert.classList.remove("alert_new");
}
function getAlert(type, msg) {
    for (var e_alert of e_alerts.children) {
        if (e_alert.classList.contains("alert_" + type) && e_alert.children[0].innerText == msg) {
            return e_alert;
        }
    }
    return null;
}
function removeAlert(type, msg, all = false) {
    var e_alert = getAlert(type, msg);
    if (e_alert == null) {
        return;
    }

    var newCount = parseInt(e_alert.getAttribute("count")) - 1;
    if (newCount === 0 || all) {
        e_alert.remove();
        return;
    }

    e_alert.setAttribute("count", newCount);
    var e_alertCount = e_alert.children[1];
    if (newCount === 1) {
        e_alertCount.innerText = "";
    } else {
        e_alertCount.innerText = " x" + newCount;
    }
}
function getAlertCount(type, msg) {
    var e_alert = getAlert(type, msg);
    if (e_alert == null) {
        return 0;
    }
    return parseInt(e_alert.getAttribute("count"));
}
function getAlerts(type) {
    var alerts = [];
    for (var e_alert of e_alerts.children) {
        alerts.push(e_alert.children[0].innerText);
    }
    return alerts;
}
function updateAlerts(type, msgs) {
    var msgsCompressed = new Map();
    for (var msg of msgs) {
        if (msgsCompressed.has(msg)) {
            msgsCompressed.set(msg, msgsCompressed.get(msg) + 1);
        } else {
            msgsCompressed.set(msg, 1);
        }
    }
    for (var alert of getAlerts(type)) {
        if (!msgsCompressed.has(alert)) {
            removeAlert(type, alert, true);
        }
    }
    msgsCompressed.forEach((count, msg) => {
        var oldCount = getAlertCount(type, msg);
        while (count > oldCount) {
            addAlert(type, msg);
            oldCount++;
        }
        while (count < oldCount) {
            removeAlert(type, msg);
            oldCount--;
        }
    });
}