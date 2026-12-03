using ScreamSim.Core.Import;
using ScreamSim.Core.Model;
using Xunit.Abstractions;

namespace ScreamSim.Core.Tests;

/// <summary>The import form's contents: what is read from code and CAD, and what is left to ask.</summary>
public class DraftTests(CadFixture cad, ITestOutputHelper output) : IClassFixture<CadFixture>
{
    private static readonly string CodeZip = Path.Combine(TestData.RepoRoot, "testdata", "4766_2026Competition-main.zip");
    private static readonly CodeScan Code = CodeScan.ScanZip(CodeZip);

    [Fact]
    public void The_swerve_constants_are_read_from_the_code()
    {
        var s = Code.Swerve!;
        Assert.Equal("TunerConstants.java", s.Source);
        Assert.Equal("canivore", s.CanBus);
        Assert.Equal(21, s.PigeonId);
        Assert.Equal(5.902777777777778, s.DriveRatio);
        Assert.Equal(18.75, s.SteerRatio);
        Assert.Equal(3.125, s.CouplingRatio);
        Assert.Equal(0.0508, s.WheelRadiusM!.Value, 6);
        Assert.Equal(new CodeModule("fl", 1, 0, 8, 0.27305, 0.27305), s.Modules[0] with { XM = Math.Round(s.Modules[0].XM, 5), YM = Math.Round(s.Modules[0].YM, 5) });
        Assert.Equal([(3, 2, 9), (7, 6, 11), (5, 4, 10)], s.Modules.Skip(1).Select(m => (m.Drive, m.Steer, m.Encoder)));
        Assert.Equal(-0.27305, s.Modules[3].YM, 5);
        Assert.Equal(68.02, Code.PathPlanner!.MassKg);
        Assert.Equal("krakenX60FOC", Code.PathPlanner.DriveMotorType);
    }

    [Fact]
    public void Every_other_motor_is_found_with_what_follows_it()
    {
        var groups = Code.Groups.ToDictionary(g => g.Name);
        Assert.Equal(["climber", "flywheel", "indexer", "intake", "intakeRoller"], groups.Keys.Order());
        Assert.Equal([20], groups["climber"].Motors);
        Assert.Equal(45, groups["climber"].SensorToMechanismRatio);
        Assert.Equal(60, groups["climber"].StatorLimitA);
        Assert.Equal(2.256 * 0.0254, groups["climber"].PulleyDiameterM!.Value, 9);
        Assert.Equal([12], groups["intake"].Motors);
        Assert.Null(groups["intake"].SensorToMechanismRatio);                 // the code commands rotor turns
        Assert.Equal((-0.3, 9.0), (groups["intake"].ReverseSoftLimit, groups["intake"].ForwardSoftLimit));
        foreach (var (name, motors, opposed) in new[] { ("intakeRoller", new[] { 14, 18 }, 18), ("indexer", [13, 15], 15), ("flywheel", [16, 17], 17) })   // the flywheel is declared through the team library
        {
            Assert.Equal(motors, groups[name].Motors);
            Assert.Equal([opposed], groups[name].Opposed);
        }
        Assert.Equal(["limelight", "limelight-lclimb", "limelight-rclimb", "limelight-shooter"], Code.Cameras.Select(c => c.Name).Order());
        Assert.Empty(Code.Notes);
    }

    [Fact]
    public void Constants_resolve_through_names_units_and_arithmetic()
    {
        var scan = CodeScan.Scan(new Dictionary<string, string>
        {
            ["src/main/java/frc/robot/Constants.java"] = """
                public final class Constants {
                  public static final class Arm { public static final int kMotor = 31; public static final double kRatio = 12.0 * 60 / 18; }
                  public static final class Lift { public static final int kMotor = 32; /* public static final int kMotor = 99; */ }
                }
                """,
            ["src/main/java/frc/robot/Arm.java"] = """
                public class Arm {
                  // private final TalonFX old = new TalonFX(7);
                  private final TalonFX motor = new TalonFX(Constants.Arm.kMotor, "rio");
                  private final TalonFX lift = new TalonFX(Constants.Lift.kMotor);
                  private final TalonFX mystery = new TalonFX(Ports.lookup("arm"));
                  Arm() { cfg.Feedback.SensorToMechanismRatio = Constants.Arm.kRatio; motor.getConfigurator().apply(cfg); }
                }
                """,
        });
        Assert.Equal(["motor", "lift"], scan.Groups.Select(g => g.Name));   // two unrelated motors in one class keep their field names
        Assert.Equal((31, "rio", 40.0), (scan.Groups[0].Motors[0], scan.Groups[0].Bus, scan.Groups[0].SensorToMechanismRatio));
        Assert.Equal(32, scan.Groups[1].Motors[0]);
        Assert.Null(scan.Groups[1].SensorToMechanismRatio);
        Assert.Contains(scan.Notes, n => n.Contains("mystery") && n.Contains("Arm.java:5"));   // said, not guessed
    }

    [Fact]
    public void Modules_given_by_number_and_moved_by_name_are_read_too()
    {
        // Not the generator's layout: IDs as literals, positions from named lengths through a Translation2d.
        var scan = CodeScan.Scan(new Dictionary<string, string>
        {
            ["src/main/java/frc/robot/TunerConstants.java"] = """
                public class TunerConstants {
                  private static final double kDriveGearRatio = 7.03;
                  private static final Distance kWheelRadius = Inches.of(2);
                  private static final int kPigeonId = 0;
                  public static final Length trackWidth = Length.fromInches(21.75);
                  public static final Length wheelBase = Length.fromInches(21.5);
                  public static final Translation2d frontLeftPos =
                      new Translation2d(trackWidth.getMeters() / 2.0, wheelBase.getMeters() / 2.0);
                  public static final Translation2d frontRightPos = new Translation2d(trackWidth.getMeters() / 2.0, -wheelBase.getMeters() / 2.0);
                  public static final Translation2d backLeftPos = new Translation2d(-trackWidth.getMeters() / 2.0, wheelBase.getMeters() / 2.0);
                  public static final Translation2d backRightPos = new Translation2d(-trackWidth.getMeters() / 2.0, -wheelBase.getMeters() / 2.0);
                  private static final SwerveModuleConstantsFactory<A, B, C> ConstantCreator = null;
                  private static final SwerveModuleConstants<A, B, C>
                      module_0 = ConstantCreator.createModuleConstants(1, 0, 0, 0.489013671875, 0, 0, false, false, false);
                  private static final SwerveModuleConstants<A, B, C> module_1 = ConstantCreator.createModuleConstants(3, 2, 1, 0.07, 0, 0, true, false, false);
                  private static final SwerveModuleConstants<A, B, C> module_2 =
                      ConstantCreator.createModuleConstants(
                          5, 4, 2, -0.44, 0, 0, false, false, false);
                  private static final SwerveModuleConstants<A, B, C> module_3 = ConstantCreator.createModuleConstants(7, 6, 3, -0.37, 0, 0, true, false, false);
                  private static final SwerveModuleConstants<A, B, C>
                      frontLeft = module_0.withLocationX(frontLeftPos.getX()).withLocationY(frontLeftPos.getY());
                  private static final SwerveModuleConstants<A, B, C> frontRight = module_1.withLocationX(frontRightPos.getX()).withLocationY(frontRightPos.getY());
                  private static final SwerveModuleConstants<A, B, C> backLeft = module_2.withLocationX(backLeftPos.getX()).withLocationY(backLeftPos.getY());
                  private static final SwerveModuleConstants<A, B, C> backRight = module_3.withLocationX(backRightPos.getX()).withLocationY(backRightPos.getY());
                }
                """,
            // Two subsystems declared in one file through the team library, each with its own ratio.
            ["src/main/java/frc/robot/IntakeConstants.java"] = """
                public class IntakeConstants {
                  public static final double INTAKE_REDUCTION = 50.0;
                  public static final double ROLLERS_REDUCTION = 2.5;
                  public static final TalonFXSubsystemConfiguration WRIST_CONFIG = new TalonFXSubsystemConfiguration();
                  static {
                    WRIST_CONFIG.name = "IntakeWrist";
                    WRIST_CONFIG.masterConstants =
                        new TalonFXConstants(new CANDevice(10), InvertedValue.Clockwise_Positive);
                    WRIST_CONFIG.sensorToMechRatio = INTAKE_REDUCTION;
                    WRIST_CONFIG.statorCurrentLimit = 40;
                  }
                  public static final TalonFXSubsystemConfiguration ROLLERS_CONFIG = new TalonFXSubsystemConfiguration();
                  static {
                    ROLLERS_CONFIG.name = "IntakeRollers";
                    ROLLERS_CONFIG.masterConstants = new TalonFXConstants(new CANDevice(9), InvertedValue.Clockwise_Positive);
                    ROLLERS_CONFIG.slaveConstants =
                        new TalonFXConstants[] {
                          new TalonFXConstants(new CANDevice(7), InvertedValue.CounterClockwise_Positive)
                        };
                    ROLLERS_CONFIG.sensorToMechRatio = ROLLERS_REDUCTION;
                  }
                }
                """,
        });
        Assert.Empty(scan.Notes);
        var modules = scan.Swerve!.Modules;
        Assert.Equal(["fl", "fr", "bl", "br"], modules.Select(m => m.Name));
        // createModuleConstants takes the steer ID first.
        Assert.Equal([(0, 1, 0), (2, 3, 1), (4, 5, 2), (6, 7, 3)], modules.Select(m => (m.Drive, m.Steer, m.Encoder)));
        Assert.Equal((21.75 * 0.0254 / 2, 21.5 * 0.0254 / 2), (Math.Round(modules[0].XM, 9), Math.Round(modules[0].YM, 9)));
        Assert.Equal((-21.75 * 0.0254 / 2, -21.5 * 0.0254 / 2), (Math.Round(modules[3].XM, 9), Math.Round(modules[3].YM, 9)));
        Assert.Equal(["intakeWrist", "intakeRollers"], scan.Groups.Select(g => g.Name));
        Assert.Equal([10], scan.Groups[0].Motors);
        Assert.Equal((50.0, 40.0), (scan.Groups[0].SensorToMechanismRatio, scan.Groups[0].StatorLimitA));
        Assert.Equal(new[] { 9, 7 }, scan.Groups[1].Motors);
        Assert.Equal([7], scan.Groups[1].Opposed);
        Assert.Equal(2.5, scan.Groups[1].SensorToMechanismRatio);
    }

    [Fact]
    public void An_unfinished_form_can_be_saved_and_picked_up_again()
    {
        var first = ImportDraft.Create(cad.Package, Code, previous: null);
        first["name"].Enter("halfway");
        first["forward"].Enter("+x");
        first["joint.slider_1_1.role"].Enter("motor:climber");
        first.FillFromGroup("slider_1_1");
        first["joint.slider_1_1.zeroAt"].Enter("upper");
        first["joint.slider_1_1.drumRadiusM"].Confirm();
        first["joint.revolute_1_8.role"].Enter(ImportDraft.Passive);
        first["joint.revolute_1_8.name"].Enter("hookLeft");
        first.RefreshParts();
        first["exclude.root"].Confirm();
        var saved = first.Answers();
        Assert.Equal(new SavedAnswer("motor:climber", false), saved["joint.slider_1_1.role"]);
        Assert.True(saved["joint.slider_1_1.drumRadiusM"].Confirmed);
        Assert.DoesNotContain("massKg", saved.Keys);                       // only what the user did, not what was read

        // As if through a file, into a form made afresh.
        var json = System.Text.Json.JsonSerializer.Serialize(saved);
        var again = ImportDraft.Create(cad.Package, Code, previous: null);
        int restored = again.Restore(System.Text.Json.JsonSerializer.Deserialize<Dictionary<string, SavedAnswer>>(json)!);
        Assert.True(restored >= saved.Count);
        foreach (var (key, answer) in saved)
            Assert.Equal((answer.Value, FieldState.Known), (again[key].Value, again[key].State));
        Assert.Equal(first.Open.Select(o => o.Field.Key).Order(), again.Open.Select(o => o.Field.Key).Order());
        // A confirmation does not carry over to a suggestion that has changed.
        var changed = new Dictionary<string, SavedAnswer>(saved) { ["joint.slider_1_1.drumRadiusM"] = new SavedAnswer("0.05", true) };
        var third = ImportDraft.Create(cad.Package, Code, previous: null);
        third.Restore(changed);
        Assert.Equal(FieldState.Suggested, third["joint.slider_1_1.drumRadiusM"].State);
    }

    [Fact]
    public void One_can_id_on_two_buses_is_refused_with_the_reason()
    {
        var files = new Dictionary<string, string>
        {
            ["src/main/java/frc/robot/TunerConstants.java"] = """
                public class TunerConstants {
                  public static final CANBus kCANBus = new CANBus("canivore");
                  private static final SwerveModuleConstantsFactory<A, B, C> ConstantCreator = null;
                  private static final SwerveModuleConstants<A, B, C> FrontLeft = ConstantCreator.createModuleConstants(1, 0, 0, 0.1, 0.25, 0.25, false, false, false);
                  private static final SwerveModuleConstants<A, B, C> FrontRight = ConstantCreator.createModuleConstants(3, 2, 1, 0.1, 0.25, -0.25, false, false, false);
                  private static final SwerveModuleConstants<A, B, C> BackLeft = ConstantCreator.createModuleConstants(5, 4, 2, 0.1, -0.25, 0.25, false, false, false);
                  private static final SwerveModuleConstants<A, B, C> BackRight = ConstantCreator.createModuleConstants(7, 6, 3, 0.1, -0.25, -0.25, false, false, false);
                }
                """,
            ["src/main/java/frc/robot/Arm.java"] = "public class Arm { private final TalonFX motor = new TalonFX(7); }",
        };
        // The cure: an offset that applies only in simulation. The simulation's value is the one read.
        var cured = new Dictionary<string, string>(files);
        cured["src/main/java/frc/robot/TunerConstants.java"] = files["src/main/java/frc/robot/TunerConstants.java"]
            .Replace("private static final SwerveModuleConstantsFactory", "private static final int kSim = RobotBase.isSimulation() ? 20 : 0;\n  private static final SwerveModuleConstantsFactory")
            .Replace("createModuleConstants(7, 6, 3,", "createModuleConstants(7 + kSim, 6 + kSim, 3,");
        var fixedScan = CodeScan.Scan(cured);
        Assert.Equal((26, 27), (fixedScan.Swerve!.Modules.Single(m => m.Name == "br").Drive, fixedScan.Swerve.Modules.Single(m => m.Name == "br").Steer));
        Assert.Empty(ImportDraft.Create(cad.Package, fixedScan, previous: null).Blockers);
        var clash = ImportDraft.Create(cad.Package, CodeScan.Scan(files), previous: null);
        var blocker = Assert.Single(clash.Blockers);
        Assert.Contains("7 (the br steer motor and arm)", blocker);
        Assert.Contains("does not tell buses apart", blocker);
        Assert.False(clash.Ready);
        // The 4766 code has none.
        Assert.Empty(ImportDraft.Create(cad.Package, Code, cad.Config).Blockers);
    }

    [Fact]
    public void A_first_import_asks_for_what_neither_cad_nor_code_can_say()
    {
        var draft = ImportDraft.Create(cad.Package, Code, previous: null);
        foreach (var f in draft.Findings) output.WriteLine(f);
        foreach (var (s, f) in draft.Open) output.WriteLine($"[{s.Title}] {f.Label}: {f.State} '{f.Value}' {f.Source}");
        Assert.False(draft.Ready);
        Assert.Throws<InvalidOperationException>(() => draft.ToConfig());

        // Read, with its source.
        Assert.Equal(("68.02", FieldState.Known, "pathplanner/settings.json"), (draft["massKg"].Value, draft["massKg"].State, draft["massKg"].Source));
        Assert.Equal(FieldState.Known, draft["drive.fl.drive"].State);
        Assert.Equal(("0.5461", FieldState.Known), (draft["drive.wheelbaseM"].Value, draft["drive.wheelbaseM"].State));   // 21.5 in, from the four positions in the code
        Assert.Equal("0.5461", draft["drive.trackwidthM"].Value);
        Assert.Null(draft.Find("drive.fl.x"));                                                       // a rectangle needs no position per module
        Assert.Contains("PathPlanner's settings say 6.75", draft["drive.driveRatio"].Source);      // the two files disagree, and it says so
        Assert.Equal("krakenX60FOC", draft["drive.driveMotor"].Value);

        // Not knowable: asked.
        foreach (string key in new[] { "name", "forward" })
            Assert.Equal(FieldState.Needed, draft[key].State);
        // The steer motor is not in the code, but every module in the CAD carries the drive motor and one other.
        Assert.Equal(FieldState.Suggested, draft["drive.steerMotor"].State);
        Assert.Contains("each module in the CAD", draft["drive.steerMotor"].Source);
        Assert.Equal(FieldState.Suggested, draft["deckHeightM"].State);                              // the CAD has parts named for the bumpers
        Assert.Contains("bumper", draft["deckHeightM"].Source);

        // Nothing in the CAD says which motors drive which joint: the climber's parts are not named for it,
        // and the intake's could belong to either intake motor group. So each is asked.
        var climber = draft["joint.slider_1_1.role"];
        Assert.Equal(FieldState.Needed, climber.State);
        Assert.Contains(climber.Choices, c => c.Value == "motor:climber" && c.Text.Contains("CAN 20") && c.Text.Contains("Climber.java"));
        Assert.Equal(FieldState.Needed, draft["joint.revolute_1_7.role"].State);
        Assert.Equal(FieldState.Needed, draft["joint.revolute_1_8.role"].State);
        Assert.Null(draft.Find("joint.slider_1.role"));                                             // the empty twin is not asked about
        // Until a joint has a role, its other questions are not shown.
        Assert.DoesNotContain(draft.ShownFields, f => f.Key == "joint.revolute_1_7.ratio");
        // No joint answered yet, so every motor group is so far a roller.
        Assert.Contains(draft.ShownFields, f => f.Key == "roller.flywheel.motor");

        // Answer the joints.
        climber.Enter("motor:climber");
        draft.FillFromGroup("slider_1_1");
        Assert.Equal(("45", FieldState.Known), (draft["joint.slider_1_1.ratio"].Value, draft["joint.slider_1_1.ratio"].State));
        var drum = draft["joint.slider_1_1.drumRadiusM"];
        Assert.Equal((FieldState.Suggested, 0.028651), (drum.State, Math.Round(drum.Number, 6)));
        Assert.Contains("Climber.java", drum.Source);
        draft["joint.revolute_1_7.role"].Enter("motor:intake");
        draft.FillFromGroup("revolute_1_7");
        var ratio = draft["joint.revolute_1_7.ratio"];
        Assert.Equal(FieldState.Needed, ratio.State);                                               // the code never says
        Assert.Contains("9.3 rotor turns", ratio.Source);
        Assert.DoesNotContain(draft.ShownFields, f => f.Key.StartsWith("roller.intake."));         // no longer a roller
        Assert.Contains(draft.ShownFields, f => f.Key.StartsWith("roller.intakeRoller."));

        // Fill in everything else and it is ready.
        draft["joint.revolute_1_8.role"].Enter(ImportDraft.Passive);
        draft["joint.revolute_1_8.name"].Enter("hookLeft");
        draft["joint.revolute_1_9.role"].Enter(ImportDraft.Passive);
        draft["joint.revolute_1_9.name"].Enter("hookRight");
        draft.RefreshParts();
        // The hooks: the CAD's stops are all on the open side, so they must be pushed that way; and the two share a shaft line.
        var rests = draft["joint.revolute_1_8.rests"];
        Assert.Equal((FieldState.Suggested, "upper"), (rests.State, rests.Value));
        Assert.Contains("climber", rests.Source);
        var tied = draft["joint.revolute_1_8.movesWith"];
        Assert.Equal((FieldState.Suggested, "revolute_1_9"), (tied.State, tied.Value));
        Assert.Contains(draft.ShownFields, f => f.Key == "reassign.right_intake_shoulder.intake" && f.State == FieldState.Suggested);
        Assert.Contains(draft.ShownFields, f => f.Key == "exclude.root" && f.State == FieldState.Suggested);
        for (int pass = 0; pass < 3; pass++)
            foreach (var (_, f) in draft.Open.ToList())
            {
                if (f.State == FieldState.Suggested) f.Confirm();
                else if (f.Kind == FieldKind.Choice) f.Enter(f.Choices[0].Value);
                else if (f.Kind == FieldKind.Text) f.Enter("robot");
                else if (f.Kind == FieldKind.Bool) f.Enter("false");
                else if (f.Kind == FieldKind.Vector) f.Enter(string.Join(", ", Enumerable.Repeat("0.1", f.Arity)));
                else f.Enter("0.5");
            }
        Assert.True(draft.Ready, string.Join("; ", draft.Open.Select(o => o.Field.Key)));

        var config = draft.ToConfig();
        Assert.Equal(["climber", "intake"], config.Mechanisms.Select(m => m.Name).Order());
        Assert.Equal(["flywheel", "indexer", "intakeRoller"], config.Rollers.Select(r => r.Name).Order());
        Assert.Equal("hookLeft", config.Import.PassiveJoints["revolute_1_8"]);
        Assert.Empty(config.Import.FixedJoints);
        Assert.Equal([("hookLeft", "upper", "hookRight"), ("hookRight", "upper", "hookLeft")], config.Passives.Select(p => (p.Name, p.RestsToward, p.MovesWith)));
        Assert.Equal(4, config.Cameras.Count);
        Assert.Contains("^root$", config.Import.ExcludeLinks);
        // And the result imports.
        var model = ImportPipeline.Run(cad.Package, config).Model;
        Assert.Equal(["chassis", "climber", "hookLeft", "hookRight", "intake"], model.Bodies.Select(b => b.Name).Order());
        Assert.Contains(model.GetBody("intake").Parts, p => p.Link == "right_intake_shoulder");
    }

    [Fact]
    public void A_second_import_keeps_every_answer_and_asks_only_about_what_is_new()
    {
        var draft = ImportDraft.Create(cad.Package, Code, cad.Config);
        var open = draft.Open.ToList();
        foreach (var (s, f) in open) output.WriteLine($"[{s.Title}] {f.Label}: {f.State} '{f.Value}' {f.Source}");
        // The code names a fourth Limelight that the robot.json never had.
        var only = Assert.Single(open).Field;
        Assert.Equal(("camera.limelight.use", "false", FieldState.Suggested), (only.Key, only.Value, only.State));
        only.Confirm();
        Assert.True(draft.Ready);

        var config = draft.ToConfig();
        Assert.True(ImportJob.SameSettings(cad.Config.ToJson(), config.ToJson()), "re-importing changed robot.json");
        Assert.Equal(cad.Config.ToJson(), config.ToJson());
    }

    [Fact]
    public void Where_pieces_go_is_worked_out_from_the_cad_and_the_shot_map()
    {
        var context = new ImportContext(PieceDiameterM: 0.150, PieceMassKg: 0.215, TargetHeightM: 72 * 0.0254, Source: "the 2026 REBUILT field");
        var draft = ImportDraft.Create(cad.Package, Code, previous: null, context);
        Assert.Equal(("0.15", FieldState.Known, "the 2026 REBUILT field"), (draft["pieces.diameter"].Value, draft["pieces.diameter"].State, draft["pieces.diameter"].Source));
        Assert.Equal(FieldState.Needed, draft["pieces.carries"].State);
        Assert.DoesNotContain(draft.ShownFields, f => f.Key == "hopper.capacity");     // not asked until it is known to carry pieces
        Assert.False(draft.PieceStudyDue);

        foreach (var (key, value) in new[]
        {
            ("forward", "+x"), ("deckHeightM", "0.175"),
            ("joint.revolute_1_7.role", "motor:intake"), ("joint.revolute_1_7.name", "intakePivot"), ("joint.slider_1_1.role", "motor:climber"),
            ("joint.revolute_1_8.role", ImportDraft.Fixed), ("joint.revolute_1_9.role", ImportDraft.Fixed), ("pieces.carries", "true"),
        })
        {
            draft[key].Enter(value);
            if (key.EndsWith(".role")) draft.FillFromGroup(key.Split('.')[1]);
        }
        draft.RefreshParts();
        Assert.True(draft.PieceStudyDue);
        var job = draft.PlanPieceStudy(out string studyKey);
        draft.ApplyPieceStudy(job(cad.Package), studyKey);
        Assert.False(draft.PieceStudyDue);

        // The hopper: found, and about the size the team counts it as.
        var centre = draft["hopper.center"];
        Assert.Equal(FieldState.Known, centre.State);
        Assert.Contains("worked out from the CAD", centre.Source);
        double[] c = centre.Vector!, s = draft["hopper.size"].Vector!;
        Assert.InRange(c[0] - s[0] / 2, -0.15, -0.05);                   // back at the shooter
        Assert.InRange(c[0] + s[0] / 2, 0.52, 0.66);                     // front inside the extension
        Assert.InRange(s[1], 0.58, 0.70);
        Assert.InRange(c[2] - s[2] / 2, 0.175, 0.26);                    // a piece on the floor has its centre a radius above the deck
        var capacity = draft["hopper.capacity"];
        Assert.Equal(FieldState.Suggested, capacity.State);
        Assert.InRange(capacity.Number, 30, 55);                         // the team runs it at 40

        // The intake: the pivoting part that reaches the floor ahead of the bumper, when it is down.
        Assert.Equal((FieldState.Suggested, "revolute_1_7"), (draft["intake.mechanism"].State, draft["intake.mechanism"].Value));
        Assert.Equal("upper", draft["intake.at"].Value);
        draft["intake.roller"].Enter("intakeRoller");
        double[] zc = draft["intake.center"].Vector!, zs = draft["intake.size"].Vector!;
        Assert.InRange(zc[0] - zs[0] / 2, 0.33, 0.46);                   // from the front bumper
        Assert.InRange(zc[0] + zs[0] / 2, 0.58, 0.68);                   // out to the rollers
        Assert.InRange(zs[1], 0.55, 0.70);
        Assert.Equal(0.17, zc[2] + zs[2] / 2, 2);

        // The shooter: with where the piece leaves and the wheel's size, the shot map in the code gives angle and efficiency.
        draft["shooter.flywheel"].Enter("flywheel");
        draft["shooter.feeder"].Enter("indexer");
        draft["shooter.wheelRadiusM"].Enter("0.0508");
        draft["shooter.exit"].Enter("0, 0.08, 0.56");
        draft["shooter.spin"].Enter("1");
        draft.RefreshParts();
        var angle = draft["shooter.launchAngleDeg"];
        Assert.Equal(FieldState.Suggested, angle.State);
        Assert.Contains("SHOOTER_VELOCITY_MAP", angle.Source);
        Assert.InRange(angle.Number, 62, 74);                            // tuned by hand against the same map: 68.5
        Assert.InRange(draft["shooter.efficiency"].Number, 0.40, 0.52);  // and 0.455
        double[] feed = draft["shooter.feedCenter"].Vector!;
        Assert.InRange(feed[0], -0.08, 0.12);                            // by the shooter, on its lane, on the floor
        Assert.InRange(feed[1], 0.0, 0.16);
        Assert.InRange(feed[2], 0.2, 0.3);
        Assert.DoesNotContain(draft["intake.roller"].Choices, ch => ch.Value == "climber");   // a motor that drives a joint is not offered as a roller

        // A shooter as wide as a drum takes pieces right across and can throw three at once.
        Assert.Equal((FieldState.Suggested, 0.15), (draft["shooter.width"].State, draft["shooter.width"].Number));
        draft["shooter.width"].Enter("0.5");
        draft.RefreshParts();
        Assert.Equal(0.5, draft["shooter.feedSize"].Vector![1]);
        Assert.Equal(0.08, draft["shooter.feedCenter"].Vector![1], 3);
        draft["shooter.width"].Enter("0.15");
        // With a hood the angle is not fitted to the shot map, which was made with the hood moving. It comes
        // from the geometry: square to the line from the hood's axis to the exit. (The intake's pivot stands in for a hood here.)
        draft["shooter.direction"].Enter("180");
        draft["shooter.hood"].Enter("revolute_1_7");
        draft["shooter.launchAngleDeg"].Enter("");
        draft.RefreshParts();
        Assert.Equal(FieldState.Suggested, draft["shooter.launchAngleDeg"].State);
        Assert.Contains("hood", draft["shooter.launchAngleDeg"].Source);
        var hooded = draft["shooter.launchAngleDeg"].Number;
        draft["shooter.hood"].Enter("");
        draft["shooter.direction"].Enter("0");
        draft["shooter.launchAngleDeg"].Enter("");
        draft.RefreshParts();
        Assert.Contains("SHOOTER_VELOCITY_MAP", draft["shooter.launchAngleDeg"].Source);
        Assert.NotEqual(hooded, draft["shooter.launchAngleDeg"].Number);

        // A bad vector is a problem, not a guess.
        draft["shooter.exit"].Enter("0, 0.08");
        Assert.NotNull(draft["shooter.exit"].Problem());
        draft["shooter.exit"].Enter("0, 0.08, 0.56");

        for (int pass = 0; pass < 3; pass++)
            foreach (var (_, f) in draft.Open.ToList())
            {
                if (f.State == FieldState.Suggested) f.Confirm();
                else if (f.Kind == FieldKind.Choice) f.Enter(f.Choices[^1].Value);
                else if (f.Kind == FieldKind.Text) f.Enter("robot");
                else if (f.Kind == FieldKind.Bool) f.Enter("false");
                else if (f.Kind == FieldKind.Vector) f.Enter(string.Join(", ", Enumerable.Repeat("0.1", f.Arity)));
                else f.Enter("0.5");
            }
        Assert.True(draft.Ready, string.Join("; ", draft.Open.Select(o => o.Field.Key)));
        var config = draft.ToConfig();
        Assert.Equal(0.15, config.Collision.PieceDiameterM);
        Assert.True(config.Hopper.Capacity > 1);
        var intake = Assert.Single(config.Intakes);
        Assert.Equal(("intakeRoller", "intakePivot"), (intake.Roller, intake.Requires!.Mechanism));
        Assert.Equal(-0.2073, intake.Requires.Above!.Value, 3);          // within an eighth of its travel of fully down
        Assert.True(intake.DeliverVelocityM[0] < 0);                     // let go moving back into the hopper
        var shooter = Assert.Single(config.Shooters);
        Assert.Equal(("flywheel", "indexer", 1.0), (shooter.Flywheel, shooter.Feeder, shooter.SpinRatio));
        var conveyor = Assert.Single(config.Conveyors);
        Assert.Equal("indexer", conveyor.Roller);
        Assert.True(conveyor.DirectionM[0] < 0);                         // toward the feeder at the back
        // And what it describes can be built: the inside of the hopper is generated around that space.
        Assert.NotNull(CollisionBuilder.HopperSpace(config));
    }

    [Fact]
    public void A_hook_folds_where_the_cad_says_the_rest_plate_holds_it()
    {
        var model = cad.Result.Model;
        // The right hook by itself is only its plate, which the rest plate lets open gradually.
        var alone = PassiveSolver.Solve(cad.Package, model, "hookRight", ["intakePivot", "climber"])!;
        Assert.Equal(("climber", "upper", true, true), (alone.Follows, alone.RestsToward, alone.RestInferred, alone.Constrained));
        // Tied to the left hook, whose shaft carries the pieces that slide on the rest plate, it is held folded for longer.
        var both = PassiveSolver.Solve(cad.Package, model, ["hookLeft", "hookRight"], ["intakePivot", "climber"])!;
        var fold = new PassiveConfig { Points = both.Points.ToArray() };
        Assert.InRange(fold.PositionAt(0), 0, 0.3);                       // carriage down: folded
        Assert.InRange(fold.PositionAt(-0.03), 0, 0.1);                   // still folded 3 cm up
        Assert.InRange(alone.Points.Count > 0 ? new PassiveConfig { Points = alone.Points.ToArray() }.PositionAt(-0.03) : 0, 0.5, 1.2);
        Assert.Equal(Math.PI / 2, fold.PositionAt(-0.06), 2);             // open by 6 cm
        Assert.Equal(Math.PI / 2, fold.PositionAt(-0.2159), 2);
        // Told it rests folded, nothing ever moves it.
        var shut = PassiveSolver.Solve(cad.Package, model, "hookRight", ["climber"], "lower")!;
        Assert.False(shut.Constrained);
        Assert.All(shut.Points, p => Assert.Equal(0, p[1]));
        Assert.True(PassiveSolver.Coaxial(model, "hookLeft", "hookRight"));
        Assert.False(PassiveSolver.Coaxial(model, "hookLeft", "intakePivot"));
    }

    [Fact]
    public void Without_code_the_drivetrain_is_asked_for_rather_than_assumed()
    {
        var draft = ImportDraft.Create(cad.Package, code: null, previous: null);
        Assert.Equal(FieldState.Needed, draft["drive.driveRatio"].State);
        Assert.Equal(FieldState.Needed, draft["drive.fl.drive"].State);
        // The wheels in the CAD give the layout once the front is known, as a suggestion.
        Assert.Equal(FieldState.Needed, draft["drive.wheelbaseM"].State);
        draft["forward"].Enter("+x");
        draft.RefreshParts();
        Assert.Equal(FieldState.Suggested, draft["drive.wheelbaseM"].State);
        Assert.InRange(draft["drive.wheelbaseM"].Number, 0.536, 0.556);   // the code says 0.5461; a wheel's bounds put it within a centimetre
        Assert.Contains("wheel", draft["drive.wheelbaseM"].Source);
        Assert.Equal(FieldState.Needed, draft["massKg"].State);
        Assert.Contains(draft.Findings, f => f.Contains("No robot code was given"));
        // With no motors known, a joint can still be fixed or passive.
        Assert.Equal([ImportDraft.Fixed, ImportDraft.Passive], draft["joint.revolute_1_7.role"].Choices.Select(c => c.Value));
    }

    [Fact]
    public void The_front_of_the_robot_can_be_any_cad_axis()
    {
        var config = RobotConfig.FromJson(cad.Config.ToJson());
        var asDrawn = ImportPipeline.Run(cad.Package, config).Model;
        config.Chassis.Forward = "+y";
        var turned = ImportPipeline.Run(cad.Package, config).Model;
        // A part that was ahead of centre in CAD y is now ahead in x; what was ahead in x is now to the right.
        var before = asDrawn.ZeroPoseInChassis("intakePivot").T;
        var after = turned.ZeroPoseInChassis("intakePivot").T;
        Assert.Equal(before.Y, after.X, 9);
        Assert.Equal(-before.X, after.Y, 9);
        Assert.Equal(before.Z, after.Z, 9);
    }
}
