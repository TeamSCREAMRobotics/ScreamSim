using System;
using System.Collections.Generic;
using System.Linq;
using Godot;
using ScreamSim.Core.Geometry;
using ScreamSim.Core.Model;
using ScreamSim.Core.Sim;

namespace ScreamSim.App;

/// <summary>
/// Watches what the robot runs into. The bumpers are for hitting things; everything else is not.
/// When a mechanism, or anything fixed to the frame above the bumpers, meets the field, the energy
/// it had to take is compared with what its material is estimated to take (ImpactModel), and the
/// driver is told when that was a hard hit or one that would likely have bent something.
/// </summary>
public partial class Main
{
    private ImpactTracker? _impacts;
    /// <summary>Which body of the robot model each collision shape stands for; shapes not listed are the chassis.</summary>
    private readonly Dictionary<ulong, string> _shapeBody = [];
    private readonly Dictionary<RigidBody3D, (Vector3 Linear, Vector3 Angular)> _lastMotion = [];
    /// <summary>Top of the frame-and-bumper block, metres above the floor. Contact at or below it is the bumpers doing their job.</summary>
    private double _bumperTopM = 0.20;
    /// <summary>Contacts before this time are not hits: the robot has just been picked up and put down.</summary>
    private double _impactsFrom;
    private double _ramSpeed, _ramAt = 1.5;
    private int _ramTimes = 1;
    private bool _tiltDebug;
    private int _tiltTicks;
    private double _tiltPitch, _tiltRoll, _tiltAccel, _tiltNext, _tiltLight = double.MaxValue;
    private Vec2 _tiltLastV;
    private ImpactModel? _impactModel;
    private bool _impactDebug;
    private ImpactReport? _impactShown;
    private double _impactShownUntil;

    private IEnumerable<RigidBody3D> ImpactBodies() => _mechColliders.Values.Prepend(_chassis);

    private void BuildImpacts()
    {
        if (_model == null) return;
        _impactModel = new ImpactModel(_model);
        _impacts = new ImpactTracker(_impactModel);
        _impactDebug = OS.GetCmdlineUserArgs().Contains("--impact-debug");     // print every contact, bumpers included
        foreach (var body in ImpactBodies()) { body.ContactMonitor = true; body.MaxContactsReported = 24; }
    }

    /// <summary>The robot was moved by hand: whatever it now touches was not run into.</summary>
    private void ForgetImpacts(bool counts)
    {
        _lastMotion.Clear();
        _impactsFrom = (_session?.Time ?? 0) + 0.3;
        if (counts) { _impacts?.Reset(); _impactShown = null; }
    }

    private void StepImpacts()
    {
        if (_impacts == null || _model == null) return;
        var toChassis = _chassis.GlobalTransform.AffineInverse();
        (Vector3 Linear, Vector3 Angular) chassisNow = (_chassis.LinearVelocity, _chassis.AngularVelocity);
        var chassisBefore = _lastMotion.GetValueOrDefault(_chassis, chassisNow);
        _lastMotion[_chassis] = chassisNow;
        if (_session.Time < _impactsFrom) return;
        var chassisCentre = _chassis.GlobalTransform * _chassis.CenterOfMass;
        foreach (var body in ImpactBodies())
        {
            var state = PhysicsServer3D.BodyGetDirectState(body.GetRid());
            if (state == null) continue;
            for (int i = 0; i < state.GetContactCount(); i++)
            {
                // Only the field's structures count: not the floor, and not game pieces.
                if (state.GetContactColliderObject(i) is not PhysicsBody3D other || (other.CollisionLayer & LayerStructure) == 0) continue;
                // Where the robot touched and which way it was pushed. The engine's own impulse figure is an
                // estimate that it repeats every step, so the energy is worked out here from the robot's mass
                // and how fast that spot was moving. Only speed straight into the surface counts: rubbing
                // along a wall scuffs a part but does not load it the way running into the wall does.
                var normal = state.GetContactLocalNormal(i);
                if (state.GetContactImpulse(i).Dot(normal) < 0) normal = -normal;      // whichever way the engine points it, it is the way the robot was pushed
                var at = state.GetContactLocalPosition(i);
                // The robot as one rigid thing, just before this step: a mechanism that meets a wall has the whole robot behind it.
                var arm = at - chassisCentre;
                // Another robot is moving too: what counts is how fast the two were closing.
                var theirs = other is RigidBody3D ? state.GetContactColliderVelocityAtPosition(i) : Vector3.Zero;
                float closing = -(chassisBefore.Linear + chassisBefore.Angular.Cross(arm) - theirs).Dot(normal);
                if (closing <= 0) continue;
                var axes = _chassis.GlobalTransform.Basis.Inverse();
                double energy = ImpactModel.StopEnergy(_config.Chassis.MassKg, ToVec(_chassis.Inertia), ToVec(axes * arm), ToVec(axes * normal), closing);
                float size = (float)energy;

                string part = RobotModel.ChassisName;
                uint owner = body.ShapeFindOwner(state.GetContactLocalShape(i));
                if (body.ShapeOwnerGetOwner(owner) is Node shape && _shapeBody.TryGetValue(shape.GetInstanceId(), out var named)) part = named;
                var inRobot = ToField(toChassis * at);
                bool bumper = part == RobotModel.ChassisName && inRobot.Z <= _bumperTopM;
                var inBody = _model.PoseInChassis(part, _colliderJoints).Inverse().Apply(inRobot);
                if (_impactDebug) GD.Print($"  contact t={_session.Time:F3} {(bumper ? "bumper" : part)} vs {other.Name}: closing {closing:F2} m/s, energy {energy:F1} J of {0.5 * _config.Chassis.MassKg * chassisBefore.Linear.LengthSquared():F1} J, at robot ({inRobot.X:F2},{inRobot.Y:F2},{inRobot.Z:F2}), capacity {_impactModel!.CapacityAt(part, inBody).Joules:F1} J");
                if (bumper) continue;
                _impacts.Add(part, FieldPartName(other.Name), inBody, size, closing, _session.Time);
            }
        }
        foreach (var report in _impacts.Step(_session.Time))
        {
            // A hit already on screen is replaced by its own final numbers, or by a worse one, never by a lesser one.
            if (_impactShown == null || _elapsed > _impactShownUntil || report.Body == _impactShown.Body || report.Severity >= _impactShown.Severity)
            {
                _impactShown = report;
                _impactShownUntil = _elapsed + 8;
            }
            GD.Print($"IMPACT{(report.Final ? "" : " (so far)")}: t={_session.Time:F2} {report.Body} hit {report.Against} at {report.SpeedMps:F2} m/s: {report.EnergyJ:F1} J against {report.CapacityJ:F1} J ({report.Material}), {report.Severity * 100:F0}%");
        }
    }

    private static Vec3 ToVec(Vector3 v) => new(v.X, v.Y, v.Z);

    /// <summary>"tower rung 27 in bar" as the field file names it, without the simulator's own suffixes.</summary>
    private static string FieldPartName(StringName name)
    {
        string text = name.ToString();
        foreach (string suffix in new[] { " bar", " surface" }) if (text.EndsWith(suffix, StringComparison.Ordinal)) text = text[..^suffix.Length];
        // Godot numbers nodes that share a name: "guardrail2", "@guardrail@12".
        return text.Trim('@').TrimEnd("0123456789@".ToCharArray()).Trim();
    }

    private static string RobotPartName(string body) => body == RobotModel.ChassisName ? "The frame above the bumpers" : char.ToUpperInvariant(body[0]) + body[1..];

    /// <summary>The hit to tell the driver about now, in a sentence, and whether damage was likely; null when there is none.</summary>
    private (string Text, bool Damage)? ImpactNote()
    {
        if (_impactShown is not { } hit || _elapsed > _impactShownUntil) return null;
        string made = hit.Material.Length > 0 ? hit.Material + " parts" : "parts";
        return hit.Level >= 2
            ? ($"Damage likely: {RobotPartName(hit.Body)} hit the {hit.Against} at {hit.SpeedMps:F1} m/s, about {hit.Severity * 100:F0}% of what its {made} are estimated to take.", true)
            : ($"Hard hit: {RobotPartName(hit.Body)} hit the {hit.Against} at {hit.SpeedMps:F1} m/s, about {hit.Severity * 100:F0}% of what its {made} are estimated to take.", false);
    }
}
