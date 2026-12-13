# Implementing the Sendable Interface for a Subsystem

If there's a variable you want to share between the dashboard and code, you can use the `initSendable()` method to make that bridge.

For example, if you want to tune a shooter's PID values, without having to edit preferences and redeploy every time, you can overwrite the `initSendable()` method like this:  (simplified version of 2026 shooter implementation)

```java
// in Shooter.java:
@Override
public void initSendable(SendableBuilder builder) {
    super.initSendable(builder);

    builder.addDoubleProperty(
        "ShooterP",
        () -> p,
        val -> {
            p = val;
            updatePIDF(p, i, d, f);
        });
    builder.addDoubleProperty(
        "ShooterI",
        () -> i,
        val -> {
            i = val;
            updatePIDF(p, i, d, f);
        });
    builder.addDoubleProperty(
        "ShooterD",
        () -> d,
        val -> {
            d = val;
            updatePIDF(p, i, d, f);
        });
    builder.addDoubleProperty(
        "ShooterF",
        () -> f,
        val -> {
            f = val;
            updatePIDF(p, i, d, f);
        });
}
```

Let's take a deeper look into the code for this example.

---
Here we override the `initSendable()` method of the `Shooter` subsystem:

```java
@Override
public void initSendable(SendableBuilder builder)
```

This is needed because the superclass `SubsystemBase` defines its own implementation, and for the `Shooter`, we want to add our own code.

Here's a flowchart that shows a simple class hierarchy:

```mermaid
flowchart TD
    A[class Shooter]
    B[class ShockwaveSubsystemBase]
    C[class SubsystemBase]
    D([interface Sendable])

    A-- extends -->B
    B-- ... which extends -->C
    C-- ... which implements -->D
```

The `Sendable` interface and `SubsystemBase` class are provided by WPILib. The ShockwaveSubsystemBase class is made by us, and adds our own things on top of the provided base class (SStop, dashboard integration, etc.). And of course, the Shooter class is made by us, specifically for the robot in the year's competition.

Here is the `initSendable()` implementation from the `SubsystemBase` class, which adds some useful information for debugging subsystem code:
```java
// in SubsystemBase.java:
@Override
public void initSendable(SendableBuilder builder) {
    builder.setSmartDashboardType("Subsystem");

    builder.addBooleanProperty(".hasDefault", () -> getDefaultCommand() != null, null);
    builder.addStringProperty(
        ".default",
        () -> getDefaultCommand() != null ? getDefaultCommand().getName() : "none",
        null);
    builder.addBooleanProperty(".hasCommand", () -> getCurrentCommand() != null, null);
    builder.addStringProperty(
        ".command",
        () -> getCurrentCommand() != null ? getCurrentCommand().getName() : "none",
        null);
}
```

---

Now lets look at the next line in our example:
```java
super.initSendable(builder);
```
This calls the superclass' (`SubsystemBase`) `initSendable()` method. When writing your own implementation, it should always include this line.

---

These next lines add our PIDF variables for the `Shooter`:

```java
builder.addDoubleProperty(
    "ShooterP",
    () -> p,
    val -> {
        p = val;
        updatePIDF(p, i, d, f);
    });
builder.addDoubleProperty(
    "ShooterI",
    () -> i,
    val -> {
        i = val;
        updatePIDF(p, i, d, f);
    });
builder.addDoubleProperty(
    "ShooterD",
    () -> d,
    val -> {
        d = val;
        updatePIDF(p, i, d, f);
    });
builder.addDoubleProperty(
    "ShooterF",
    () -> f,
    val -> {
        f = val;
        updatePIDF(p, i, d, f);
    });
```

Let's go more into depth on what this does.

---

```java
builder.addDoubleProperty( <--
    "ShooterP",
    () -> p,
    val -> {
        p = val;
        updatePIDF(p, i, d, f);
    });
```

On this first part, we call the `addDoubleProperty` method on `builder`. This basically adds a variable to the dashboard that is a double. You can also call `addStringProperty`, `addBooleanProperty`, etc., to add other types of data to the dashboard.

---

```java
builder.addDoubleProperty(
    "ShooterP", <--
    () -> p,
    val -> {
        p = val;
        updatePIDF(p, i, d, f);
    });
```

This part tells the dashboard that the property we want to add is called "ShooterP". This makes it easier to find the property in the dashboard, and lets other people looking at the dashboard know what it is.

---

```java
builder.addDoubleProperty(
    "ShooterP",
    () -> p, <--
    val -> {
        p = val;
        updatePIDF(p, i, d, f);
    });
```

This part is the getter callback for the property. The getter returns a value ("getting" the value). Here we use a lambda, indicated by the `() -> `, that returns `p`, which is the P value of the Shooter. This can also be a function, such as something like `Shooter::getShooterP`, but since we only need to return one variable, we can use a lambda to not take up space.

<details>
<summary>what is a callback?</summary>

A callback is basically a function that can be called by another function, in this example, the `addDoubleProperty` method expects a callback that returns a `double`.
</details>

---

```java
builder.addDoubleProperty(
    "ShooterP",
    () -> p,
    val -> {                    <--
        p = val;                <--
        updatePIDF(p, i, d, f); <--
    });                         <--
```

These lines define the setter callback, which "sets" the value, this part is also a lambda because it is shorter to write it out as one than use a method. And just like the getter, you can also put a function in.

The lambda is indicated by the `->`. The `()` are implied to be around `val`, and the `{}` mean that it is a multiline lambda (a lambda that can have more than one statement).

We can break this lambda down to fully understand what it does.

---

```java
val -> {
    p = val;
    updatePIDF(p, i, d, f);
}
```

Can be written as

```java
(val) -> {
    p = val;
    updatePIDF(p, i, d, f);
}
```

... which makes it a little easier to understand. because it looks similar to a function definition, just without the name.

A lambda is like a function, except it doesn't have a name. This is good for short instructions, like what we have in our example.

```java
(val) -> { <--
    p = val;
    updatePIDF(p, i, d, f);
}
```

Here we have the parameter `val`, which is required by the callback. You can choose any name you want for this parameter, but `val` is short and understandable (val is short for value).

---

```java
(val) -> {
    p = val; <--
    updatePIDF(p, i, d, f);
}
```

This line sets our `p` variable to the new value given by the dashboard.

It is good practice to have a limit on the setter if an unexpected value can cause issues. Having a limit can also prevent typos, such as accidentally adding an extra 0, from breaking the robot. You can use `Math.min()` to choose the lowest value between two values. It would look like this in our example:

```java
(val) -> { <--
    p = Math.min(MAX_P, val);
    updatePIDF(p, i, d, f);
}
```

---

```java
(val) -> {
    p = val;
    updatePIDF(p, i, d, f); <--
}
```

This line configures the motors to use the new PIDF values.

---

You can also choose to make the setter (or getter) callback null, which makes it do nothing. This is good for when you want to show a variable, but dont want people to be able to change it from the dashboard. An example use for this could be for a target RPM for the shooter:

```java
builder.addDoubleProperty(
    "ShooterRPM",
    () -> shooterRPM,
    null); // wont do anything when asked to change the property
```

---

When you start the robot code, all of these properties get added to the dashboard. The syntax is like this: `/SmartDashboard/[the name of the subsystem]/[the name of the property]`

---

Now that we have gone through that whole statement, the others are the same, just different letters.

With this amazing new knowledge you have of the Sendable interface, you can now implement it into other subsystems yourself!