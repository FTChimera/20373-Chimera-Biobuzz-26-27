package org.firstinspires.ftc.teamcode.planners.tree;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.planners.Constants;
import org.firstinspires.ftc.teamcode.planners.Position;
import org.junit.Test;

import java.util.EnumSet;

/**
 * The selector's time budget: a leg (or a reposition toward one)
 * only starts when its conservative no-tag budget plus the park
 * drive fits in the time remaining.
 */
public class GardenSoloLegSelectorTest {

    @Test
    public void repositionBudgetIncludesTheLegItEnables() {
        // After the post-switch garden feed (2 batches, garden intake
        // done) the selector wants REPOSITION toward NORTH_FLOWER.
        // Repositioning alone scores nothing, so its budget is the
        // corridor plus the north-flower leg.
        double budget = GardenSoloLegSelector.budgetSeconds(
                TreeState.Selection.REPOSITION, Position.GARDEN_SHOOT, 2,
                EnumSet.of(TreeState.IntakeArea.GARDEN));
        assertEquals(Constants.Tree.LegBudgetSec.REPOSITION
                        + Constants.Tree.LegBudgetSec.NORTH_FLOWER,
                budget, 1e-9);
    }

    @Test
    public void legBudgetsAreTheNamedConstants() {
        assertEquals(Constants.Tree.LegBudgetSec.WEST_FLOWER,
                GardenSoloLegSelector.budgetSeconds(TreeState.Selection.WEST_FLOWER,
                        Position.GARDEN_SHOOT, 0, EnumSet.noneOf(TreeState.IntakeArea.class)),
                1e-9);
        assertEquals(Constants.Tree.LegBudgetSec.GARDEN_TO_LOADING,
                GardenSoloLegSelector.budgetSeconds(TreeState.Selection.GARDEN_TO_LOADING,
                        Position.GARDEN_SHOOT, 1, EnumSet.noneOf(TreeState.IntakeArea.class)),
                1e-9);
        assertEquals(0.0,
                GardenSoloLegSelector.budgetSeconds(TreeState.Selection.NONE,
                        Position.GARDEN_SHOOT, 2, EnumSet.allOf(TreeState.IntakeArea.class)),
                1e-9);
    }

    @Test
    public void repositionAtNineSecondsRemainingDoesNotFit() {
        // Garden Solo sim timeline: post-switch garden feed ends with
        // ~8.7 s remaining, park estimate from garden ~4.83 s. The
        // old selector repositioned anyway and the park interrupt
        // cancelled the north-flower leg seconds later. Budgeted, it
        // parks directly from garden.
        double budget = GardenSoloLegSelector.budgetSeconds(
                TreeState.Selection.REPOSITION, Position.GARDEN_SHOOT, 2,
                EnumSet.of(TreeState.IntakeArea.GARDEN));
        assertFalse(GardenSoloLegSelector.fitsInTime(budget, 4.83, 8.68));
        assertFalse(GardenSoloLegSelector.fitsInTime(budget, 4.83, 9.0));
        assertTrue(GardenSoloLegSelector.fitsInTime(budget, 4.83, 20.0));
    }

    @Test
    public void gardenLegAfterPreloadsFits() {
        // Preload feed ends ~24.9 s remaining; the garden leg is the
        // longest budgeted leg and must still start.
        double budget = GardenSoloLegSelector.budgetSeconds(
                TreeState.Selection.GARDEN_TO_LOADING, Position.GARDEN_SHOOT, 1,
                EnumSet.noneOf(TreeState.IntakeArea.class));
        assertTrue(GardenSoloLegSelector.fitsInTime(budget, 4.83, 24.88));
    }
}
