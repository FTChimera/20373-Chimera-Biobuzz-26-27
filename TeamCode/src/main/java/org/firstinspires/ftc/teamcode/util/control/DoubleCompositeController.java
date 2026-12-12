package org.firstinspires.ftc.teamcode.util.control;

/**
 * Scalar {@link CompositeController} convenience type.
 */
public class DoubleCompositeController extends CompositeController<Double> {
    public DoubleCompositeController(DoubleCompositeConstants constants) {
        super(constants);
    }

    /**
     * The wrapped flywheel controller returns 0.0 before its first update;
     * match that here instead of the generic composite's null, so a reset
     * (or not-yet-updated) controller reads as zero power rather than
     * throwing on unboxing.
     */
    @Override
    public Double getOutput() {
        Double output = super.getOutput();
        return output == null ? 0.0 : output;
    }
    
    public DoubleCompositeController(
            Controller<Double, Double, Double> nearController,
            Controller<Double, Double, Double> farController,
            double threshold) {
        this(new DoubleCompositeConstants(nearController, farController, threshold));
    }
}
