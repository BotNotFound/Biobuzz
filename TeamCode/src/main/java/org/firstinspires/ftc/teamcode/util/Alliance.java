package org.firstinspires.ftc.teamcode.util;

public enum Alliance {
    RED,
    BLUE;

    /** Returns the value for this alliance. */
    public <T> T pick(T red, T blue) {
        return this == BLUE ? blue : red;
    }

    public Alliance other() {
        return this == BLUE ? RED : BLUE;
    }
}
