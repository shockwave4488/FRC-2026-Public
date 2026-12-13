// Execute in the Inspect Menu on Friendly Dashboard
// ----------> Make sure to set the gear ratio to 1 first <----------

// Setup
var motors = ["BACK_RIGHT", "BACK_LEFT", "FRONT_RIGHT", "FRONT_LEFT"];
motors = motors.map(name => "/SmartDashboard/" + name + " Actual Angle (rot)");

// Get first value
var initial = motors.map(name => parseFloat(netTables.entries[name]));

// Get second value
var end = motors.map(name => parseFloat(netTables.entries[name]));

// Calculate ratio
var actualRotations = 20;
for (var i = 0; i < 4; i++) {
    var motor = motors[i];
    var diff = end[i] - initial[i];
    var ratio = diff / actualRotations;
    console.log(motor + ": " + ratio);
}