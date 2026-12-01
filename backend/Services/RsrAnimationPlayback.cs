using System.Text.Json;

namespace bloom.Services;

// Commands expire and are delivered at most once. Never retry a motion command
// after losing its acknowledgment, since the robot may already have started it.
public sealed class RsrAnimationPlayback
{
    private readonly object gate = new();
    private readonly Dictionary<Guid, Command> commands = new();

    public sealed record Command(Guid Id, Guid Robot, Guid Session, string Owner,
        JsonElement Behavior, DateTimeOffset Expires, string State = "queued");

    public Command? Queue(Guid robot, Guid session, string owner, JsonElement behavior, TimeSpan? lifetime = null)
    {
        lock (gate)
        {
            var now = DateTimeOffset.UtcNow;
            foreach (var id in commands.Where(pair => pair.Value.Expires.AddMinutes(2) < now)
                         .Select(pair => pair.Key).ToArray())
                commands.Remove(id);
            if (commands.Values.Any(c => c.Robot == robot && c.Expires > now &&
                    c.State is "queued" or "delivered"))
                return null;
            var command = new Command(Guid.NewGuid(), robot, session, owner, behavior, now + (lifetime ?? TimeSpan.FromSeconds(15)));
            commands.Add(command.Id, command);
            return command;
        }
    }

    public Command? Pending(Guid robot)
    {
        lock (gate)
            return commands.Values.FirstOrDefault(c => c.Robot == robot &&
                c.State == "queued" && c.Expires > DateTimeOffset.UtcNow);
    }

    public bool Deliver(Guid id) => Transition(id, "queued", "delivered");

    public bool Report(Guid robot, Guid id, bool started)
    {
        lock (gate)
            return commands.TryGetValue(id, out var command) && command.Robot == robot &&
                Transition(id, "delivered", started ? "started" : "unconfirmed");
    }

    public string? Status(Guid id, string owner, Guid? session = null)
    {
        lock (gate)
        {
            if (!commands.TryGetValue(id, out var command) || command.Owner != owner || (session.HasValue && command.Session != session.Value)) return null;
            return command.Expires <= DateTimeOffset.UtcNow
                ? command.State switch { "queued" => "expired", "delivered" => "unconfirmed", _ => command.State }
                : command.State;
        }
    }

    private bool Transition(Guid id, string from, string to)
    {
        lock (gate)
        {
            if (!commands.TryGetValue(id, out var command) || command.State != from ||
                command.Expires <= DateTimeOffset.UtcNow) return false;
            commands[id] = command with { State = to };
            return true;
        }
    }
}
