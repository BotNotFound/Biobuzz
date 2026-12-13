package org.firstinspires.ftc.teamcode.util;

import java.util.Arrays;

/** Piecewise-linear lookup table: interpolates between points, holds the end values outside. */
public final class InterpLUT {
    private InterpLUT() {
    }

    /**
     * Returns y at x. The points need not be sorted (they may be edited live in FTC Dashboard),
     * so they are sorted by x here.
     */
    public static double get(double[] xs, double[] ys, double x) {
        Integer[] order = new Integer[xs.length];
        for (int i = 0; i < order.length; i++) order[i] = i;
        Arrays.sort(order, (a, b) -> Double.compare(xs[a], xs[b]));

        int first = order[0];
        int last = order[order.length - 1];
        if (x <= xs[first]) return ys[first];
        if (x >= xs[last]) return ys[last];

        for (int k = 1; k < order.length; k++) {
            int lo = order[k - 1];
            int hi = order[k];
            if (x <= xs[hi]) {
                double span = xs[hi] - xs[lo];
                if (span == 0) return ys[hi];
                return ys[lo] + (ys[hi] - ys[lo]) * (x - xs[lo]) / span;
            }
        }
        return ys[last];
    }
}
