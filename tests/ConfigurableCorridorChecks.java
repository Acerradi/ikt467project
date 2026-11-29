import java.nio.file.Path;
import org.nlogo.headless.HeadlessWorkspace;

/** Run from the repository root using the NetLogo 7 runtime and jar. */
public class ConfigurableCorridorChecks {
    private static HeadlessWorkspace world;
    private static final String MIXED = "set door-positions \"48 10\" set light-positions \"42 18\" "
        + "set crossing-positions \"35 25\" ";
    private static final String RUN_STATE = "(list door-xs light-xs crossing-xs branch-doors branch-lights wall-segments elapsed-seconds ticks "
        + "spawned-count (map [p -> [(list who xcor ycor vx vy)] of p] sort pedestrians))";

    private static void check(String condition, String message) throws Exception {
        if (!Boolean.TRUE.equals(world.report(condition))) throw new AssertionError(message);
    }

    private static void basicLayout() throws Exception {
        world.command("setup");
        check("door-xs = [12 46] and light-xs = [22] and crossing-xs = [33]",
            "The default interface layout did not load");
        world.command("set door-positions \"\" set light-positions \"\" set crossing-positions \"\" "
            + "set horizontal-rate 0 set vertical-rate 0 setup go");
        check("empty? door-xs and empty? light-xs and empty? crossing-xs and length wall-segments = 2",
            "A plain corridor should only have its two outside walls");
        world.command(MIXED + "setup spawn-horizontal go");
        check("door-xs = [10 48] and light-xs = [18 42] and crossing-xs = [25 35]",
            "Repeated features were not built in position order");

        Object original = world.report(RUN_STATE);
        for (String invalid : new String[]{"set door-positions \"not-a-number\"", "set door-positions \"60\"",
                "set door-positions \"10 10\"", "set light-positions \"26\""}) {
            boolean rejected = false;
            try {
                world.command(MIXED + invalid + " setup");
            } catch (org.nlogo.api.LogoException expected) {
                rejected = true;
            }
            if (!rejected) throw new AssertionError("Accepted invalid layout: " + invalid);
            if (!original.equals(world.report(RUN_STATE))) throw new AssertionError("Invalid setup erased the active run");
        }
        System.out.println("PASS default, empty, repeated and invalid layouts");
    }

    private static void clickLayout() throws Exception {
        world.command("set door-positions \"\" set light-positions \"\" set crossing-positions \"\" "
            + "set horizontal-rate 0 set vertical-rate 0 setup "
            + "edit-corridor-at \"Door\" 10.7 12 edit-corridor-at \"Traffic light\" 21.3 14 "
            + "edit-corridor-at \"90\u00b0 crossing\" 29.7 10");
        check("door-xs = [11] and light-xs = [21] and crossing-xs = [30] and ticks = 0 "
            + "and [pcolor] of patch 21 12 = gray + 2 and [pcolor] of patch 30 7 = white",
            "Pre-run clicks did not build the chosen features at the nearest metre: "
            + world.report("(list door-xs light-xs crossing-xs ticks placement-status "
                + "([pcolor] of patch 21 12) ([pcolor] of patch 30 7))"));
        check("corridor-layout-plan = (list door-xs light-xs crossing-xs)",
            "The position fields and visible layout disagree after placement");

        Object saved = world.report(RUN_STATE);
        for (String click : new String[]{"\"Door\" 49 7", "\"Door\" 0 12", "\"Traffic light\" 12 12",
                "\"Door\" 11 12", "\"Remove\" 52 12"}) {
            world.command("edit-corridor-at " + click);
            if (!saved.equals(world.report(RUN_STATE))) throw new AssertionError("Rejected click changed the layout: " + click);
            check("corridor-layout-plan = (list door-xs light-xs crossing-xs)", "Rejected click changed the position fields");
        }
        world.command("edit-corridor-at \"Remove\" 22.6 12");
        check("light-xs = [] and door-xs = [11] and crossing-xs = [30] "
            + "and [pcolor] of patch 21 12 = white", "Clicking inside the road did not remove the light");

        world.command("spawn-horizontal go");
        check("count pedestrians = 1 and ticks > 0", "Editing test needs a live pedestrian");
        saved = world.report(RUN_STATE);
        world.command("edit-corridor-at \"Door\" 43 12 edit-corridor-at \"Remove\" 31 12");
        if (!saved.equals(world.report(RUN_STATE))) throw new AssertionError("A staged click modified the active run");
        check("corridor-layout-plan = [[11 43] [] []]", "Successive staged clicks did not update the draft");
        world.command("setup go");
        check("door-xs = [11 43] and light-xs = [] and crossing-xs = [] and ticks > 0 "
            + "and not any? pedestrians", "The next run did not use the edited layout");
        System.out.println("PASS click placement, removal, rejected clicks and staging edits during a run");
    }

    private static void placeHorizontal(double x, double y, int direction) throws Exception {
        world.command("spawn-horizontal ask max-one-of pedestrians [who] [set travel-direction " + direction
            + " setxy " + x + " " + y + " set goal-x " + (direction > 0 ? "open-right" : "open-left")
            + " set goal-y ycor set wx " + direction + " * desired-speed set vx wx set wy 0 set vy 0]");
    }

    private static void clickBranches() throws Exception {
        world.command("set door-positions \"\" set light-positions \"\" set crossing-positions \"20 40\" "
            + "set horizontal-rate 0 set vertical-rate 0 set door-width 1.5 setup "
            + "edit-corridor-at \"Door\" 20.4 18.8 edit-corridor-at \"Door\" 39.5 19.2 "
            + "edit-corridor-at \"Traffic light\" 19.3 5.2 edit-corridor-at \"Traffic light\" 40.3 4.9");
        check("branch-doors = [[20 19] [40 19]] and branch-lights = [[20 5] [40 5]] "
            + "and empty? door-xs and empty? light-xs and [pcolor] of patch 20 5 = gray + 2",
            "Clicks must rotate the features into the chosen branch, independently of other branches");
        Object original = world.report(RUN_STATE);
        for (String click : new String[]{"\"Door\" 20 1", "\"Door\" 20 6", "\"Door\" 20 8.8",
                "\"Traffic light\" 40 17", "\"Door\" 34 5", "\"90\u00b0 crossing\" 20 7"}) {
            world.command("edit-corridor-at " + click);
            if (!original.equals(world.report(RUN_STATE))) throw new AssertionError("Accepted invalid branch click " + click);
        }
        try {
            world.command("set door-positions \"[30 19]\" setup");
            throw new AssertionError("Accepted a feature without a parent branch");
        } catch (org.nlogo.api.LogoException expected) {
            if (!original.equals(world.report(RUN_STATE))) throw new AssertionError("An orphan erased the active run");
        }
        world.command("set door-positions \"[20 19] [40 19]\" edit-corridor-at \"Remove\" 19.4 6.5");
        check("branch-lights = [[40 5]] and [pcolor] of patch 20 5 = white "
            + "and [pcolor] of patch 40 5 = gray + 2", "Remove must affect only the clicked branch road");
        world.command("edit-corridor-at \"Traffic light\" 20 5 spawn-horizontal go");
        original = world.report(RUN_STATE);
        world.command("edit-corridor-at \"Remove\" 20 12 edit-corridor-at \"90\u00b0 crossing\" 52 12 "
            + "edit-corridor-at \"Door\" 52 3");
        if (!original.equals(world.report(RUN_STATE))) throw new AssertionError("Draft branch edits affected the run");
        world.command("setup");
        check("crossing-xs = [40 52] and branch-doors = [[40 19] [52 3]] and branch-lights = [[40 5]]",
            "Removing a branch must remove its features, and a draft branch must accept its own features");
        System.out.println("PASS independent branch placement, feature clearances, removal and staged edits");
    }

    private static void placeVertical(int branch, double x, double y, int direction) throws Exception {
        world.command("spawn-vertical " + branch + " ask max-one-of pedestrians [who] [set travel-direction " + direction
            + " setxy " + x + " " + y + " set goal-x xcor set goal-y " + (direction > 0 ? 23 : 1)
            + " set wy travel-direction * desired-speed set vy wy set wx 0 set vx 0]");
    }

    private static void branchDoors() throws Exception {
        world.command("set crossing-positions \"20 40\" set light-positions \"\" "
            + "set door-positions \"[20 5] [20 19] [40 5] [40 19]\" set door-width 1.5 "
            + "set dt 0.05 set desired-speed-sd 0 set run-checks? true setup");
        // Two 1.25 m horizontal segments leave a 1.5 m gap in a 4 m branch.
        for (int branch : new int[]{20, 40}) {
            for (int door : new int[]{5, 19}) {
                check("length filter [w -> item 1 w = " + door + " and item 3 w = " + door
                    + " and abs (first w - " + branch + ") <= 2 and abs (item 2 w - first w) = 1.25 "
                    + "and (nearest-point-on-segment " + branch + " " + door + " w) != [" + branch + " " + door + "]] wall-segments = 2",
                    "Expected two physical posts with a clear opening in branch " + branch + " at y=" + door);
            }
        }
        placeVertical(20, 19, 2, 1);
        placeVertical(40, 41, 22, -1);
        world.command("go");
        check("all? pedestrians [length waypoints = 1 and last first waypoints = "
            + "(ifelse-value (travel-direction = 1) [5] [19]) and "
            + "abs (first first waypoints - crossing-x + travel-direction * (door-gap / 2 - body-radius)) < 1e-8]",
            "Northbound and southbound pedestrians should approach the nearest opening in their own corridor");
        world.command("repeat 800 [go]");
        check("vertical-arrivals = 2 and returned-count = 0 and wall-penetration-count = 0",
            "Both walkers must traverse their two doors and arrive without crossing a wall");
        System.out.println("PASS northbound and southbound walkers traversed successive vertical doorways");
    }

    private static void branchLights() throws Exception {
        world.command("set crossing-positions \"20 40\" set door-positions \"\" "
            + "set light-positions \"[20 5] [20 19] [40 19]\" set dt 0.07 "
            + "set desired-speed-sd 0 set start-green? false set switch-time 2 setup");
        placeVertical(20, 20, 2.6, 1);    // near the south road, approaching from below
        placeVertical(20, 20.7, 21.4, -1); // near the north road, approaching from above
        placeVertical(20, 19, 5, 1);      // already crossing the south road
        placeVertical(40, 40, 2.6, 1);    // only the north road exists in this branch
        placeHorizontal(3, 12, 1);
        world.command("repeat 28 [go]");
        check("not lights-green? and abs (elapsed-seconds - 1.96) < 1e-9 and count pedestrians = 5",
            "A red phase with only branch signals must retain all five fixtures");
        check("all? pedestrians with [goal-x = 20] [abs (stop-y - 2.8) < 1e-9 and ycor <= 2.8 + 1e-9] "
            + "and all? pedestrians with [goal-x = 20.7] [abs (stop-y - 21.2) < 1e-9 and ycor >= 21.2 - 1e-9]",
            "Pedestrians crossed a red stop line in the northbound or southbound direction");
        check("all? pedestrians with [goal-x = 19] [ycor > 7 and abs (stop-y - 16.8) < 1e-9] "
            + "and all? pedestrians with [crossing-x = 40] [ycor > 4 and abs (stop-y - 16.8) < 1e-9] "
            + "and all? pedestrians with [crossing-x = false] [stop-y = false and stop-x = false and xcor > 5]",
            "A vertical signal stopped a walker already on its road or affected an unrelated stream");
        world.command("go");
        check("lights-green? and abs (elapsed-seconds - 2.03) < 1e-9 and abs (dt - 0.07) < 1e-12 "
            + "and all? pedestrians [stop-y = false and stop-x = false]", "Vertical-only signals did not turn green");
        world.command("repeat 16 [go]");
        check("any? pedestrians with [goal-x = 20 and ycor > 3] and any? pedestrians with [goal-x = 20.7 and ycor < 21]",
            "Held walkers did not proceed in both directions during green");

        // A fast follower closes a 0.52 m gap to a leader standing on the red stop line.
        world.command("set light-positions \"[20 5]\" set dt 0.05 set switch-time 20 setup set potential-strength 0");
        placeVertical(20, 20, 2.8, 1);
        placeVertical(20, 20, 2.28, 1);
        world.command("ask max-one-of pedestrians [ycor] [set wy 0 set vy 0] repeat 10 [go]");
        check("contact-step-count > 0 and count pedestrians = 2 and "
            + "all? pedestrians [ycor <= 2.8 + 1e-8] and worst-min-separation >= minimum-separation - 1e-8",
            "Pressure from a follower broke the branch stop line or minimum separation");
        world.command("set door-positions \"[20 19]\" set switch-time 5 setup");
        placeVertical(20, 20.8, 2.1, 1);
        world.command("repeat 90 [go]");
        check("count pedestrians = 1 and [ycor] of one-of pedestrians <= 2.8 + 1e-8",
            "The walker did not wait at the light before its door");
        world.command("repeat 700 [go]");
        check("vertical-arrivals = 1 and returned-count = 0 and wall-penetration-count = 0",
            "A walker could not traverse a signal and a door on its own branch");
        System.out.println("PASS branch-specific red stops, crowd pressure, road clearance and green release");
    }

    private static void doors() throws Exception {
        world.command(MIXED + "set start-green? true set dt 0.02 set door-width 1.5 setup");
        placeHorizontal(3, 14, 1);
        placeHorizontal(54, 10, -1);
        world.command("go");
        check("all? pedestrians [item 0 first waypoints = (ifelse-value (travel-direction = 1) [10] [48])]",
            "Walkers from opposite entrances did not target their nearest door");
        check("all? pedestrians [abs (abs (item 1 first waypoints - 12) - (door-gap / 2 - body-radius)) < 1e-8]",
            "Off-centre routes did not aim inside the doorposts");
        world.command("ask pedestrians [set xcor ifelse-value (travel-direction = 1) [12] [46]] go");
        check("all? pedestrians [item 0 first waypoints = (ifelse-value (travel-direction = 1) [48] [10])]",
            "Walkers did not start aiming at the next door");
        System.out.println("PASS consecutive doors in both travel directions");
    }

    private static void lights() throws Exception {
        world.command("set door-positions \"\" set crossing-positions \"\" set light-positions \"18 42\" "
            + "set start-green? false set dt 0.07 set switch-time 2 setup");
        placeHorizontal(15.6, 11, 1);
        placeHorizontal(44.4, 13, -1);
        placeHorizontal(18, 13, 1);
        world.command("repeat 28 [go]");
        check("not lights-green? and abs (elapsed-seconds - 1.96) < 1e-9",
            "Signal changed before the phase boundary");
        check("all? pedestrians with [goal-y = 11] [abs (stop-x - 15.8) < 1e-9 and xcor <= 15.8 + 1e-9] "
            + "and all? pedestrians with [travel-direction = -1] [abs (stop-x - 44.2) < 1e-9 and xcor >= 44.2 - 1e-9]",
            "The red signals did not hold both directions at the appropriate curbs");
        check("all? pedestrians with [travel-direction = 1 and goal-y = 13] [xcor > 20 and abs (stop-x - 39.8) < 1e-9]",
            "A pedestrian already on the first road could not continue towards the next red light");
        world.command("go");
        check("lights-green? and abs (elapsed-seconds - 2.03) < 1e-9 and abs (dt - 0.07) < 1e-12 "
            + "and all? pedestrians [stop-x = false]", "Split light interval failed to release all curbs");
        System.out.println("PASS nearest red curbs, through traffic and green release");
    }

    private static void mixedTraffic() throws Exception {
        world.command(MIXED + "set dt 0.05 set horizontal-rate 0 set vertical-rate 0 "
            + "set desired-speed-sd 0 setup spawn-vertical 25 spawn-vertical 35 "
            + "ask pedestrians [set travel-direction ifelse-value (crossing-x = 25) [1] [-1] "
            + "setxy crossing-x (ifelse-value (travel-direction = 1) [2] [22]) "
            + "set goal-x crossing-x set goal-y ifelse-value (travel-direction = 1) [23] [1]] "
            + "repeat 500 [go]");
        check("spawned-count = 2 and vertical-arrivals = 2 and returned-count = 0 and not any? pedestrians",
            "Walkers could not pass north and south through their own crossing corridors");
        world.command("set horizontal-rate 0.2 set vertical-rate 0.1 set desired-speed-sd 0.26 "
            + "set start-green? true set switch-time 6 set simulation-seed 42 set run-checks? true setup "
            + "spawn-vertical 25 spawn-vertical 35");
        check("any? pedestrians with [crossing-x = 25] and any? pedestrians with [crossing-x = 35]",
            "Each configured crossing needs its own perpendicular stream");
        world.command("repeat 1800 [go]");
        check("vertical-arrivals > 0 and horizontal-arrivals > 0 and "
            + "arrived-count = horizontal-arrivals + vertical-arrivals and "
            + "spawned-count = count pedestrians + arrived-count + returned-count",
            "Traffic did not traverse the mixed corridor with correct population accounting");
        check("wall-penetration-count = 0 and pass-through-events = 0 "
            + "and worst-min-separation >= minimum-separation - 1e-8",
            "Mixed traffic violated a wall or pedestrian clearance");
        System.out.println("PASS mixed traffic for 90 simulated seconds: "
            + world.report("(list horizontal-arrivals vertical-arrivals returned-count count pedestrians)"));
    }

    public static void main(String[] args) throws Exception {
        world = HeadlessWorkspace.newInstance();
        try {
            world.open(Path.of("scenarios/ConfigurableCorridor.nlogox").toAbsolutePath().toString());
            basicLayout();
            clickLayout();
            doors();
            lights();
            mixedTraffic();
            clickBranches();
            branchDoors();
            branchLights();
        } finally {
            world.dispose();
        }
    }
}
