using System.Text.RegularExpressions;
using ScreamSim.Core.Model;

namespace ScreamSim.Core.Import;

public sealed record ImportResult(RobotModel Model, ImportAudit Audit);

/// <summary>Runs the whole import for a zip and a robot.json: reduce, reassign, estimate mass, audit.</summary>
public static class ImportPipeline
{
    public static ImportResult Run(UrdfPackage package, RobotConfig config)
    {
        var options = new ReduceOptions { RootPose = ReduceOptions.RootPoseFor(config.Chassis.Forward) };
        foreach (var m in config.Mechanisms) options.Mechanisms[m.Joint] = m.Name;
        foreach (var (joint, body) in config.Import.PassiveJoints) options.Mechanisms[joint] = body;
        options.Reassignments.AddRange(config.Import.Reassign.Select(r => new Reassignment(r.Link, r.Body)));

        var model = ModelReducer.Reduce(package.Urdf, options);
        if (config.Import.ExcludeLinks.Count > 0)
        {
            var exclude = config.Import.ExcludeLinks
                .Select(p => new Regex(p, RegexOptions.IgnoreCase | RegexOptions.CultureInvariant)).ToList();
            foreach (var body in model.Bodies)
                body.Parts.RemoveAll(part => exclude.Any(r => r.IsMatch(part.Link) || r.IsMatch(part.MeshFile)));
        }
        MassEstimator.Apply(model, package, ToMassOptions(config.Import));
        MaterialEstimator.Apply(model, package);
        var audit = ImportAudit.Build(package, model, config.Chassis.MassKg);
        return new ImportResult(model, audit);
    }

    /// <summary>Fills in what is worked out from the geometry once the bodies are known: what is solid, and how passive parts move.</summary>
    public static void Derive(UrdfPackage package, RobotModel model, RobotConfig config)
    {
        model.Colliders = CollisionBuilder.Build(package, model, config);
        model.Passives = [];
        var mechanisms = config.Mechanisms.Select(m => m.Name).ToList();
        foreach (var passive in config.Passives.Where(p => p.Points.Length == 0 && model.Bodies.Any(b => b.Name == p.Name)))
        {
            if (model.Passives.Any(p => p.Name == passive.Name)) continue;
            // Parts tied together are solved as one.
            var tied = config.Passives.Where(p => p.Points.Length == 0 && model.Bodies.Any(b => b.Name == p.Name) &&
                (p.Name == passive.Name || p.MovesWith == passive.Name || passive.MovesWith == p.Name)).ToList();
            string? rest = tied.Select(p => p.RestsToward.ToLowerInvariant()).FirstOrDefault(r => r is "lower" or "upper");
            if (PassiveSolver.Solve(package, model, tied.Select(p => p.Name).ToList(), mechanisms, rest) is not { Points.Count: > 0 } fold) continue;
            foreach (var p in tied)
                model.Passives.Add(new PassiveConfig { Name = p.Name, RestsToward = fold.RestsToward, MovesWith = p.MovesWith, Follows = fold.Follows, Points = fold.Points.ToArray() });
        }
    }

    public static MassOptions ToMassOptions(ImportConfig import) => new()
    {
        Rules = import.Materials.Select(r => new MaterialRule(r.Pattern, ToMaterial(r.Material, r.Infill))).ToList(),
        Default = import.DefaultMaterial == null ? null : ToMaterial(import.DefaultMaterial, null),
    };

    private static Material ToMaterial(string name, double? infill) => name.ToLowerInvariant() switch
    {
        "aluminum" or "aluminium" => Material.Aluminum,
        "steel" => Material.Steel,
        "polycarbonate" => Material.Polycarbonate,
        "rubber" => Material.Rubber,
        "wood" => Material.Wood,
        "foam" => Material.Foam,
        "pla" => Material.Pla(infill ?? 0.30),
        _ => throw new ArgumentException($"Unknown material '{name}'."),
    };
}
