using ScreamSim.Core.Import;
using ScreamSim.Core.Model;

// Command-line front end for the importer, until the in-app import screen exists.
//
//   screamsim candidates <export.zip>              list the joints that could be mechanisms
//   screamsim import <export.zip> <robot.json>     print the audit, work out what is solid, write model.json beside robot.json

if (args.Length >= 2 && args[0] == "candidates")
{
    using var package = UrdfPackage.Open(args[1]);
    Console.WriteLine($"{"joint",-20} {"type",-10} {"lower",9} {"upper",9} {"parts",6} {"cad kg",8}");
    foreach (var c in ImportAudit.ListCandidates(package.Urdf))
        Console.WriteLine($"{c.Joint,-20} {c.Type,-10} {c.Lower,9:F4} {c.Upper,9:F4} {c.PartCount,6} {c.CadMassKg,8:F3}{(c.Empty ? "  (empty: likely a cut twin)" : "")}");
    return 0;
}

if (args.Length >= 3 && args[0] == "import")
{
    using var package = UrdfPackage.Open(args[1]);
    var config = RobotConfig.Load(args[2]);
    var result = ImportPipeline.Run(package, config);
    Console.Write(result.Audit);

    Console.WriteLine("Working out what is solid...");
    ImportPipeline.Derive(package, result.Model, config);
    foreach (var g in result.Model.Colliders.GroupBy(c => c.Body))
        Console.WriteLine($"  {(g.Key.Length == 0 ? "chassis" : g.Key),-16} {g.Count(),4} boxes");

    string modelPath = Path.Combine(Path.GetDirectoryName(Path.GetFullPath(args[2]))!, "model.json");
    File.WriteAllText(modelPath, result.Model.ToJson());
    Console.WriteLine($"Wrote {modelPath}");

    Console.WriteLine("Baking meshes...");
    var bake = MeshBaker.Bake(package, result.Model);
    string meshFolder = Path.Combine(Path.GetDirectoryName(modelPath)!, "meshes");
    bake.WriteTo(meshFolder);
    foreach (var b in bake.Bodies)
        Console.WriteLine($"  {b.Body,-16} parts={b.Parts,-4} dropped={b.DroppedParts,-4} triangles {b.SourceTriangles,9:N0} -> {b.Triangles,7:N0}  {b.Glb.Length / 1024.0,6:F0} KiB");
    Console.WriteLine($"Triangles {bake.SourceTriangles:N0} -> {bake.Triangles:N0}. Wrote {bake.Bodies.Count} files to {meshFolder}");
    return 0;
}

if (args.Length >= 2 && args[0] == "scan")
{
    //   screamsim scan <robot project folder or zip>     what can be read from the robot code
    var scan = CodeScan.ScanPath(args[1]);
    Console.WriteLine($"{scan.JavaFiles} Java files");
    if (scan.Swerve is { } s)
    {
        Console.WriteLine($"Swerve ({s.Source}): bus '{s.CanBus}', pigeon {s.PigeonId}, drive {s.DriveRatio}, steer {s.SteerRatio}, coupling {s.CouplingRatio}, wheel radius {s.WheelRadiusM} m, slip {s.SlipCurrentA} A");
        foreach (var m in s.Modules) Console.WriteLine($"  {m.Name}: drive {m.Drive}, steer {m.Steer}, encoder {m.Encoder} at ({m.XM:F4}, {m.YM:F4})");
    }
    if (scan.PathPlanner is { } p)
        Console.WriteLine($"PathPlanner: mass {p.MassKg} kg, MOI {p.MoiKgM2}, wheel radius {p.WheelRadiusM}, gearing {p.DriveGearing}, COF {p.WheelCof}, motor {p.DriveMotorType}, limit {p.DriveCurrentLimitA} A");
    foreach (var g in scan.Groups)
        Console.WriteLine($"Motors '{g.Name}' ({g.Source}): {string.Join(", ", g.Motors)} opposed [{string.Join(", ", g.Opposed)}] bus '{g.Bus}' ratio {g.SensorToMechanismRatio} stator {g.StatorLimitA} soft limits {g.ReverseSoftLimit}..{g.ForwardSoftLimit} pulley {g.PulleyDiameterM} ({g.PulleySource})");
    foreach (var c in scan.Cameras) Console.WriteLine($"Camera '{c.Name}' ({c.Source})");
    foreach (var n in scan.Notes) Console.WriteLine("! " + n);
    return 0;
}

if (args.Length >= 3 && args[0] == "solid")
{
    //   screamsim solid <export.zip> <robot.json>     redo only what is solid, after changing "collision" or the piece spaces
    using var package = UrdfPackage.Open(args[1]);
    var config = RobotConfig.Load(args[2]);
    var model = ImportPipeline.Run(package, config).Model;
    ImportPipeline.Derive(package, model, config);
    foreach (var g in model.Colliders.GroupBy(c => c.Body))
        Console.WriteLine($"  {(g.Key.Length == 0 ? "chassis" : g.Key),-16} {g.Count(),4} boxes");
    foreach (var p in model.Passives) Console.WriteLine($"  {p.Name} follows {p.Follows}, rests toward its {p.RestsToward} end: " + string.Join(" ", p.Points.Select(x => $"[{x[0]:F3}, {x[1]:F2}]")));
    string modelPath = Path.Combine(Path.GetDirectoryName(Path.GetFullPath(args[2]))!, "model.json");
    File.WriteAllText(modelPath, model.ToJson());
    Console.WriteLine($"Wrote {modelPath}");
    return 0;
}

if (args.Length >= 3 && args[0] == "materials")
{
    //   screamsim materials <export.zip> <robot.json> [--write]   what each part is taken to be made of, and why
    // With --write, the materials, and the masses worked out from them, go into the model.json already beside robot.json; nothing else in it changes.
    using var package = UrdfPackage.Open(args[1]);
    var model = ImportPipeline.Run(package, RobotConfig.Load(args[2])).Model;
    foreach (var body in model.Bodies)
    {
        Console.WriteLine($"{body.Name}: {body.Parts.Count} parts, {body.MassKg:F2} kg");
        foreach (var g in body.Parts.GroupBy(p => (p.Material, p.MaterialSource)).OrderByDescending(g => g.Sum(p => p.MassKg)))
            Console.WriteLine($"    {g.Key.Material,-16} by {g.Key.MaterialSource,-8} {g.Count(),4} parts {g.Sum(p => p.MassKg),7:F2} kg   e.g. {string.Join(", ", g.OrderByDescending(p => p.MassKg).Take(3).Select(p => p.Link.Length > 34 ? p.Link[..34] : p.Link))}");
    }
    Console.WriteLine("Decided by: " + string.Join(", ", model.Bodies.SelectMany(b => b.Parts).GroupBy(p => p.MaterialSource).OrderByDescending(g => g.Count()).Select(g => $"{g.Key} {g.Count()} parts ({g.Sum(p => p.MassKg):F1} kg)")));
    if (args.Contains("--write"))
    {
        string modelPath = Path.Combine(Path.GetDirectoryName(Path.GetFullPath(args[2]))!, "model.json");
        var existing = RobotModel.FromJson(File.ReadAllText(modelPath));
        var found = model.Bodies.SelectMany(b => b.Parts.Select(p => (Key: (b.Name, p.Link, p.MeshFile), Part: p))).GroupBy(x => x.Key).ToDictionary(g => g.Key, g => g.First().Part);
        int set = 0, missing = 0;
        foreach (var body in existing.Bodies)
            foreach (var part in body.Parts)
            {
                if (found.TryGetValue((body.Name, part.Link, part.MeshFile), out var from)) { part.Material = from.Material; part.MaterialSource = from.MaterialSource; part.CenterM = from.CenterM; part.MassKg = from.MassKg; part.MassSource = from.MassSource; set++; }
                else missing++;
            }
        File.WriteAllText(modelPath, existing.ToJson());
        Console.WriteLine($"Wrote materials for {set} parts to {modelPath}{(missing > 0 ? $"; {missing} parts in it are not in this export" : "")}");
    }
    return 0;
}

if (args.Length >= 4 && args[0] == "fit-shooter")
{
    //   screamsim fit-shooter <robot.json> <target height m> <distance m>:<flywheel rps> ...
    // Finds the launch angle and efficiency under which shots tuned on the real robot (flywheel
    // speed against distance from robot centre to target centre) come down through the target.
    var config = RobotConfig.Load(args[1]);
    var shooter = config.Shooters[0];
    var inv = System.Globalization.CultureInfo.InvariantCulture;
    double target = double.Parse(args[2], inv);
    var points = args.Skip(3).Select(a => a.Split(':')).Select(p => (Distance: double.Parse(p[0], inv), Rps: double.Parse(p[1], inv))).ToList();
    const double diameter = 0.150, mass = 0.215;
    double Error(double angle, double efficiency, bool print)
    {
        double sum = 0;
        foreach (var (distance, rps) in points)
        {
            double speed = efficiency * rps * 2 * Math.PI * shooter.WheelRadiusM;
            double? range = ScreamSim.Core.Game.Ballistics.RangeAtHeight(speed, angle, shooter.ExitM[2], target, diameter, mass, shooter.SpinRatio);
            double landed = range is { } r ? r + shooter.ExitM[0] : 0;
            if (print) Console.WriteLine($"  {distance,6:F2} m at {rps,5:F1} rps: {speed,5:F2} m/s, comes down at {landed,5:F2} m ({(landed - distance) * 100,+6:F0} cm)");
            sum += (landed - distance) * (landed - distance);
        }
        return Math.Sqrt(sum / points.Count);
    }
    (double Angle, double Efficiency, double Rms) best = (0, 0, double.MaxValue);
    for (double angle = 40; angle <= 85; angle += 0.5)
        for (double eff = 0.25; eff <= 1.0; eff += 0.005)
            if (Error(angle, eff, false) is var e && e < best.Rms) best = (angle, eff, e);
    Console.WriteLine($"Exit at x {shooter.ExitM[0]:F3} m, height {shooter.ExitM[2]:F3} m; wheel radius {shooter.WheelRadiusM:F4} m; spin ratio {shooter.SpinRatio:F2}; target height {target:F3} m");
    Console.WriteLine($"Best fit: launchAngleDeg {best.Angle:F2}, efficiency {best.Efficiency:F4}  (rms miss {best.Rms * 100:F1} cm)");
    Error(best.Angle, best.Efficiency, true);
    return 0;
}

if (args.Length >= 4 && args[0] == "above")
{
    //   screamsim above <export.zip> <robot.json> <z metres>     list parts whose geometry centre is above a height
    using var package = UrdfPackage.Open(args[1]);
    var result = ImportPipeline.Run(package, RobotConfig.Load(args[2]));
    double z = double.Parse(args[3], System.Globalization.CultureInfo.InvariantCulture);
    foreach (var body in result.Model.Bodies)
    {
        var bodyPose = result.Model.ZeroPoseInChassis(body.Name);
        foreach (var part in body.Parts)
        {
            if (package.Stats(part.MeshFile) is not { Triangles: > 0 } stats) continue;
            var c = (bodyPose * part.Pose).Apply(stats.Center);
            if (c.Z < z) continue;
            var chain = new List<string>();
            for (string l = part.Link; package.Urdf.ParentJoint.TryGetValue(l, out var j) && chain.Count < 6; l = j.Parent)
                chain.Add($"{j.Parent}[{j.Name}]");
            Console.WriteLine($"{body.Name,-10} {part.Link,-50} centre=({c.X:F3},{c.Y:F3},{c.Z:F3})\n             <- {string.Join(" <- ", chain)}");
        }
    }
    return 0;
}

if (args.Length >= 4 && args[0] == "where")
{
    //   screamsim where <export.zip> <robot.json> <link regex>   where matching parts sit and how they are oriented
    using var package = UrdfPackage.Open(args[1]);
    var result = ImportPipeline.Run(package, RobotConfig.Load(args[2]));
    var rx = new System.Text.RegularExpressions.Regex(args[3], System.Text.RegularExpressions.RegexOptions.IgnoreCase);
    foreach (var body in result.Model.Bodies)
        foreach (var part in body.Parts.Where(p => rx.IsMatch(p.Link)))
        {
            if (package.Stats(part.MeshFile) is not { Triangles: > 0 } s) continue;
            var pose = result.Model.ZeroPoseInChassis(body.Name) * part.Pose;
            var c = pose.Apply(s.Center);
            ScreamSim.Core.Geometry.Vec3 ax = pose.Rotate(new(1, 0, 0)), ay = pose.Rotate(new(0, 1, 0)), az = pose.Rotate(new(0, 0, 1));
            Console.WriteLine($"{part.Link,-44} centre=({c.X:F3},{c.Y:F3},{c.Z:F3}) size mm=({s.Size.X * 1000:F0},{s.Size.Y * 1000:F0},{s.Size.Z * 1000:F0}) tris={s.Triangles}");
            Console.WriteLine($"    mesh x->({ax.X:F2},{ax.Y:F2},{ax.Z:F2})  y->({ay.X:F2},{ay.Y:F2},{ay.Z:F2})  z->({az.X:F2},{az.Y:F2},{az.Z:F2})   mesh centre offset=({s.Center.X * 1000:F0},{s.Center.Y * 1000:F0},{s.Center.Z * 1000:F0})");
        }
    return 0;
}

if (args.Length >= 3 && args[0] == "field-2026")
{
    //   screamsim field-2026 <apriltags.json> <field.json>     generate the 2026 REBUILT field package
    var tags = ScreamSim.Core.Vision.AprilTagField.FromJson(File.ReadAllText(args[1]));
    var field = ScreamSim.Core.Game.Rebuilt2026.Build(tags);
    File.WriteAllText(args[2], field.ToJson());
    Console.WriteLine($"Wrote {args[2]}: {field.Boxes.Count} boxes, {field.Bumps.Count} bumps, {field.Areas.Count} areas, {field.Lines.Count} lines");
    return 0;
}

if (args.Length >= 2 && args[0] == "run")
{
    //   screamsim run <robot folder>                          headless simulator; robot code connects to it
    //   screamsim run <robot folder> --script drive [--csv f]  scripted teleop drive test
    string? script = null, csv = null;
    int port = 5810;
    for (int i = 2; i + 1 < args.Length; i += 2)
    {
        if (args[i] == "--script") script = args[i + 1];
        else if (args[i] == "--csv") csv = args[i + 1];
        else if (args[i] == "--port") port = int.Parse(args[i + 1]);
    }
    return SimHost.Run(args[1], script, csv, port);
}

if (args.Length >= 3 && args[0] == "render")
{
    //   screamsim render <robot folder> <output prefix> [solid] [body=position ...]
    //   Writes iso, side, front and top PNGs. Joints sit at zero unless given, e.g. intakePivot=-1.7
    //   "solid" draws what is solid in place of the CAD: boxes from the CAD by body, hand-written ones in orange.
    var joints = new Dictionary<string, double>();
    foreach (string a in args.Skip(3))
    {
        int eq = a.IndexOf('=');
        if (eq > 0) joints[a[..eq]] = double.Parse(a[(eq + 1)..], System.Globalization.CultureInfo.InvariantCulture);
    }
    Renderer.RenderPackage(args[1], args[2], joints, solid: args.Skip(3).Contains("solid"));
    return 0;
}

Console.Error.WriteLine("usage: screamsim candidates <export.zip>");
Console.Error.WriteLine("       screamsim render <robot folder> <output prefix> [solid] [body=position ...]");
Console.Error.WriteLine("       screamsim solid <export.zip> <robot.json>");
Console.Error.WriteLine("       screamsim scan <robot project folder or zip>");
Console.Error.WriteLine("       screamsim import <export.zip> <robot.json>");
return 2;
