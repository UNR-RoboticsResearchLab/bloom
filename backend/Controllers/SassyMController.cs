using System.ComponentModel.DataAnnotations;
using System.Security.Claims;
using System.Text.Json;
using System.Text.RegularExpressions;
using bloom.Data;
using bloom.Models;
using bloom.Services;
using Microsoft.AspNetCore.Authorization;
using Microsoft.AspNetCore.Mvc;
using Microsoft.EntityFrameworkCore;
using Microsoft.Extensions.Caching.Memory;

namespace bloom.Controllers;

[ApiController]
[Route("api/sassy-m")]
[Authorize(Policy = "CookieOnly", Roles = Role)]
[ResponseCache(NoStore = true, Location = ResponseCacheLocation.None)]
public sealed class SassyMController(
    BloomDbContext db, IRobotSessionService sessions,
    RsrAnimationPlayback playback, IConfiguration config, IMemoryCache cache) : ControllerBase
{
    public const string Role = SassyMAccountProvisioner.Role;
    private const int LevelPitch = 11;
    private sealed record KioskLink(Guid OfficeId, Guid SessionId);
    private static readonly TimeSpan SpeechTimeout = TimeSpan.FromSeconds(55);

    private static readonly (string Label, Regex Pattern, Func<SassyMOffice, string> Fact)[] Topics =
    [
        ("office hours", new(@"\boffice hours\b|\bhours\b|\bwhen\b.*\b(open|visit|meet|available)\b", RegexOptions.IgnoreCase), office => office.Hours),
        ("office location", new(@"\bwhere\b.*\b(office|room|professor|find)\b|\blocation\b|\broom number\b", RegexOptions.IgnoreCase), office => office.Location),
        ("contact information", new(@"\b(e-?mail|contact|reach)\b", RegexOptions.IgnoreCase), office => office.Contact)
    ];

    private static readonly Regex Introduction = new(
        @"^\s*(?:hi|hey|hello)(?:\s+(?:sassy\s+)?m)?[.!?\s]*$|\b(?:who are you|what can you (?:do|answer|help with))\b",
        RegexOptions.IgnoreCase);

    private static readonly Dictionary<string, (int Yaw, int Pitch)[]> Presets = new()
    {
        ["Small nod"] = [(0, 0), (0, -10), (0, 0)],
        ["Side-eye"] = [(25, 0), (25, 0), (0, 0)],
        ["Level head"] = [(0, 0)],
        ["Curious look"] = [(-20, 9), (17, 4), (0, 0)]
    };

    private string? OwnerId => User.FindFirstValue(ClaimTypes.NameIdentifier);

    private Task<SassyMOffice?> Office(CancellationToken ct) =>
        db.SassyMOffices.SingleOrDefaultAsync(office => office.OwnerId == OwnerId, ct);

    [HttpGet("dashboard")]
    public async Task<IActionResult> Dashboard(CancellationToken ct)
    {
        var office = await Office(ct);
        if (office is null) return NotFound();
        var messages = await db.SassyMMessages.AsNoTracking().Where(message => message.OfficeId == office.Id)
            .OrderByDescending(message => message.CreatedAtUtc).Take(100)
            .Select(message => new { message.Id, message.Text, message.ReplyTo, message.CreatedAtUtc }).ToListAsync(ct);
        return Ok(new { office.Id, office.Sass, office.Hours, office.Location, office.Contact, messages, presets = Presets.Keys });
    }

    [HttpPut("settings")]
    [Consumes("application/json")]
    public async Task<IActionResult> Settings(OfficeSettings request, CancellationToken ct)
    {
        var office = await Office(ct);
        if (office is null) return NotFound();
        office.Sass = request.Sass;
        office.Hours = request.Hours?.Trim() ?? "";
        office.Location = request.Location?.Trim() ?? "";
        office.Contact = request.Contact?.Trim() ?? "";
        await db.SaveChangesAsync(ct);
        return NoContent();
    }

    [AllowAnonymous]
    [HttpPost("office/{id:guid}/ask")]
    [Consumes("application/json")]
    [RequestSizeLimit(8192)]
    public async Task<IActionResult> Ask(Guid id, Question request, CancellationToken ct)
    {
        var office = await db.SassyMOffices.AsNoTracking().SingleOrDefaultAsync(item => item.Id == id, ct);
        if (office is null) return NotFound();
        return Ok(new { answer = Answer(office, request.Text) });

    }

    private static string Answer(SassyMOffice office, string question)
    {
        var sass = office.Sass;
        var matches = Topics.Where(topic => topic.Pattern.IsMatch(question))
            .Select(topic => (topic.Label, Fact: topic.Fact(office))).ToArray();
        var facts = matches.Where(topic => topic.Fact.Length > 0).Select(topic => topic.Fact).ToArray();
        if (facts.Length > 0)
        {
            var lead = sass switch {
                >= 70 => Choose("Behold, a straight answer. ", "The office files come through again. ",
                    "I have the receipts. ", "For once, the paperwork has delivered. "),
                >= 35 => Choose("Good news, this one's in my files. ", "I can actually answer that. ",
                    "I checked my extremely official notes. "),
                _ => ""
            };
            var answer = lead + string.Join("\n", facts);
            var missing = matches.Where(topic => topic.Fact.Length == 0).Select(topic => topic.Label).ToArray();
            if (missing.Length > 0)
                answer += $" I don’t have the {string.Join(" or ", missing)} yet.";
            return answer;
        }

        if (Introduction.IsMatch(question))
            return sass switch {
                >= 70 => "I’m M. The professor has a door, I have a personality. Ask me about office hours, where the office is, or how to reach them.",
                >= 35 => "I’m M, the office assistant with excellent hallway manners. Ask me about hours, location, or contact information.",
                _ => "I’m M, the professor’s office assistant. I can help with office hours, location, and contact information."
            };

        if (matches.Length > 0)
        {
            var subject = string.Join(" or ", matches.Select(topic => topic.Label));
            return sass switch {
                >= 70 => Choose($"I checked for the {subject}. The file is giving me absolutely nothing. The professor hasn’t shared it with me yet.",
                    $"The {subject}? Apparently that memo took the scenic route. I don’t have it yet.",
                    $"I’d love to sound official about the {subject}, but all I’ve got is a blank page. The professor hasn’t shared it yet."),
                >= 35 => Choose($"I looked up the {subject}. My notes are conspicuously empty. I don’t have that information yet.",
                    $"I’m still waiting on the {subject}. Even a robot can’t read a professor’s mind."),
                _ => $"I don’t have the {subject} yet."
            };
        }

        return sass switch {
            >= 70 => Choose("I run the hallway, not the whole university. That one’s for the professor. I can help with office hours, location, or contact information.",
                "That question has officially escaped my jurisdiction. Ask the professor about it. I can help you find or reach their office.",
                "I could make something up, but that would ruin my spotless hallway reputation. Ask the professor about that one.",
                "I’m the door-side assistant, not the department oracle. That question goes to the professor."),
            >= 35 => Choose("That one’s above my pay grade. Ask the professor, or ask me how to reach them.",
                "My hallway expertise has its limits. Try the professor for that one."),
            _ => "I don’t have an answer for that. Ask the professor, or ask me for office hours, location, or contact information."
        };
    }

    private static string Choose(params string[] lines) => lines[Random.Shared.Next(lines.Length)];

    [HttpPost("answer/{sessionId:guid}")]
    [Consumes("application/json")]
    [RequestSizeLimit(8192)]
    public async Task<IActionResult> AnswerAloud(Guid sessionId, Question request, CancellationToken ct)
    {
        var office = await Office(ct);
        if (office is null) return NotFound();
        var answer = Answer(office, request.Text);
        var (robot, error) = await PlaybackRobot(sessionId, office.OwnerId);
        if (error is not null) return Ok(new { answer, speechQueued = false });
        return QueueAnswer(robot, sessionId, office.OwnerId, answer);
    }

    [HttpPost("kiosk/{sessionId:guid}")]
    public async Task<IActionResult> EnableHandsFree(Guid sessionId, CancellationToken ct)
    {
        var office = await Office(ct);
        if (office is null) return NotFound();
        var (_, error) = await PlaybackRobot(sessionId, office.OwnerId);
        if (error is not null) return error;
        if (cache.TryGetValue<Guid>(("sassy-m-mic-office", office.Id), out var microphoneLink))
            cache.Remove(microphoneLink);
        var officeKey = ("hands-free-office", office.Id);
        if (cache.TryGetValue<Guid>(officeKey, out var old)) cache.Remove(old);
        var link = Guid.NewGuid();
        var duration = TimeSpan.FromHours(8);
        cache.Set(link, new KioskLink(office.Id, sessionId), duration);
        cache.Set(officeKey, link, duration);
        return Ok(new { link });
    }

    [HttpPost("kiosk/{sessionId:guid}/microphone")]
    public async Task<IActionResult> StartRobotMicrophone(Guid sessionId, CancellationToken ct)
    {
        var office = await Office(ct);
        if (office is null) return NotFound();
        var (robot, error) = await PlaybackRobot(sessionId, office.OwnerId);
        if (error is not null) return error;
        if (cache.TryGetValue<Guid>(("hands-free-office", office.Id), out var browserLink))
            cache.Remove(browserLink);
        var key = ("sassy-m-mic-office", office.Id);
        var robotKey = ("sassy-m-mic", robot);
        var duration = TimeSpan.FromHours(8);
        var link = Guid.NewGuid();
        if (cache.TryGetValue<Guid>(key, out var oldLink)) cache.Remove(oldLink);
        if (cache.TryGetValue<Guid>(robotKey, out var oldRobotLink)) cache.Remove(oldRobotLink);
        cache.Set(link, new KioskLink(office.Id, sessionId), duration);
        cache.Set(key, link, duration);
        cache.Set(robotKey, link, duration);
        return NoContent();
    }

    [HttpGet("kiosk/microphone")]
    public async Task<IActionResult> RobotMicrophoneStatus(CancellationToken ct)
    {
        var office = await Office(ct);
        if (office is null) return NotFound();
        if (!cache.TryGetValue<Guid>(("sassy-m-mic-office", office.Id), out var link)
            || !cache.TryGetValue<KioskLink>(link, out var kiosk) || kiosk is null)
            return Ok(new { state = "off" });
        if (!cache.TryGetValue<string>(("sassy-m-mic-state", link), out var state))
            return Ok(new { state = "connecting" });
        return Ok(new { state });
    }

    [HttpDelete("kiosk/microphone")]
    public async Task<IActionResult> StopRobotMicrophone(CancellationToken ct)
    {
        var office = await Office(ct);
        if (office is null) return NotFound();
        if (cache.TryGetValue<Guid>(("sassy-m-mic-office", office.Id), out var link)) cache.Remove(link);
        cache.Remove(("sassy-m-mic-office", office.Id));
        return NoContent();
    }

    internal static bool TryGetRobotKiosk(IMemoryCache cache, Guid robot, out Guid link, out Guid session)
    {
        session = Guid.Empty;
        if (!cache.TryGetValue<Guid>(("sassy-m-mic", robot), out link)
            || !cache.TryGetValue<KioskLink>(link, out var kiosk) || kiosk is null)
            return false;
        session = kiosk.SessionId;
        return true;
    }

    [AllowAnonymous]
    [HttpPost("hands-free/{link:guid}/ask")]
    [Consumes("application/json")]
    [RequestSizeLimit(8192)]
    public async Task<IActionResult> AskHandsFree(Guid link, Question request, CancellationToken ct)
    {
        if (!cache.TryGetValue<KioskLink>(link, out var kiosk) || kiosk is null) return NotFound();
        var office = await db.SassyMOffices.AsNoTracking().SingleOrDefaultAsync(item => item.Id == kiosk.OfficeId, ct);
        if (office is null) return NotFound();
        var (robot, error) = await PlaybackRobot(kiosk.SessionId, office.OwnerId);
        var answer = Answer(office, request.Text);
        return error is null ? QueueAnswer(robot, kiosk.SessionId, office.OwnerId, answer)
            : Ok(new { answer, speechQueued = false });
    }

    [AllowAnonymous]
    [HttpGet("hands-free/{link:guid}/speech/{id:guid}")]
    public async Task<IActionResult> HandsFreeSpeechStatus(Guid link, Guid id, CancellationToken ct)
    {
        if (!cache.TryGetValue<KioskLink>(link, out var kiosk) || kiosk is null) return NotFound();
        var owner = await db.SassyMOffices.Where(office => office.Id == kiosk.OfficeId).Select(office => office.OwnerId)
            .SingleOrDefaultAsync(ct);
        var state = owner is null ? null : playback.Status(id, owner, kiosk.SessionId);
        return state is null ? NotFound() : Ok(new { state });
    }

    [AllowAnonymous]
    [HttpPost("hands-free/{link:guid}/idle")]
    public async Task<IActionResult> Idle(Guid link, CancellationToken ct)
    {
        if (!cache.TryGetValue<KioskLink>(link, out var kiosk) || kiosk is null) return NotFound();
        var office = await db.SassyMOffices.AsNoTracking().SingleOrDefaultAsync(item => item.Id == kiosk.OfficeId, ct);
        if (office is null) return NotFound();
        var (robot, error) = await PlaybackRobot(kiosk.SessionId, office.OwnerId);
        if (error is not null) return error;
        var idleKey = ("kiosk-idle", robot);
        lock (cache)
        {
            if (cache.TryGetValue(idleKey, out _)) return NoContent();
            cache.Set(idleKey, true, TimeSpan.FromSeconds(20));
        }
        var behavior = JsonSerializer.SerializeToElement(new {
            name = "Idle glance", eyeGesture = "idle",
            script = new[] {
                new { at = 0.0, duration = 0.9, pose = new { head_pitch = LevelPitch, head_yaw = 0 } },
                new { at = 0.9, duration = 0.6, pose = new { head_pitch = LevelPitch - 5, head_yaw = 8 } },
                new { at = 1.5, duration = 0.9, pose = new { head_pitch = LevelPitch, head_yaw = 0 } }
            },
            expressions = Array.Empty<object>()
        });
        playback.Queue(robot, kiosk.SessionId, office.OwnerId, behavior);
        return NoContent();
    }

    private IActionResult QueueAnswer(Guid robot, Guid sessionId, string owner, string answer)
    {
        var behavior = JsonSerializer.SerializeToElement(new {
            name = "Office answer", speech = answer,
            script = Array.Empty<object>(), expressions = Array.Empty<object>()
        });
        var command = playback.Queue(robot, sessionId, owner, behavior, SpeechTimeout);
        return Ok(new { answer, speechQueued = command is not null, commandId = command?.Id });
    }

    [AllowAnonymous]
    [HttpPost("office/{id:guid}/messages")]
    [Consumes("application/json")]
    [RequestSizeLimit(8192)]
    public async Task<IActionResult> LeaveMessage(Guid id, NewMessage request, CancellationToken ct)
    {
        if (!await db.SassyMOffices.AnyAsync(office => office.Id == id, ct)) return NotFound();
        db.SassyMMessages.Add(new SassyMMessage {
            OfficeId = id, Text = request.Text.Trim(), ReplyTo = request.ReplyTo?.Trim()
        });
        await db.SaveChangesAsync(ct);
        return NoContent();
    }

    [HttpDelete("messages/{id:guid}")]
    public async Task<IActionResult> DismissMessage(Guid id, CancellationToken ct)
    {
        var office = await Office(ct);
        if (office is null) return NotFound();
        var message = await db.SassyMMessages.SingleOrDefaultAsync(item => item.OfficeId == office.Id && item.Id == id, ct);
        if (message is null) return NotFound();
        db.SassyMMessages.Remove(message);
        await db.SaveChangesAsync(ct);
        return NoContent();
    }

    [HttpPost("motion/{sessionId:guid}")]
    [Consumes("application/json")]
    public async Task<IActionResult> Play(Guid sessionId, MotionRequest request, CancellationToken ct)
    {
        if (!Presets.TryGetValue(request.Name, out var poses)) return BadRequest();
        var office = await Office(ct);
        if (office is null) return NotFound();
        var (robot, error) = await PlaybackRobot(sessionId, office.OwnerId);
        if (error is not null) return error;

        var behavior = JsonSerializer.SerializeToElement(new {
            name = request.Name,
            script = poses.Select((angle, index) => new {
                at = index * 0.8, duration = 0.8,
                pose = new { head_yaw = angle.Yaw, head_pitch = angle.Pitch + LevelPitch }
            }),
            expressions = Array.Empty<object>(),
            eyeGesture = request.Name == "Side-eye" ? "side-eye" : null
        });
        var command = playback.Queue(robot, sessionId, office.OwnerId, behavior);
        return command is null ? Conflict(new { message = "M already has a playback request in progress." })
            : Accepted(new { command.Id });
    }

    private async Task<(Guid Robot, IActionResult? Error)> PlaybackRobot(Guid sessionId, string owner)
    {
        var session = await sessions.GetSessionAsync(sessionId);
        if (session?.UserId != owner) return (Guid.Empty, Forbid());
        var robots = (await sessions.GetSessionRobotsAsync(sessionId)).Distinct().ToArray();
        if (session.ActiveLessonId is not null || robots.Length != 1
            || config[$"RsrAnimationPlayback:TokenHashes:{robots[0]:D}"]?.Length != 64)
            return (Guid.Empty, Conflict(new { message = "Pair one playback-enabled M and end any active lesson first." }));

        return (robots[0], null);
    }

    [HttpGet("motion/{id:guid}")]
    public IActionResult MotionStatus(Guid id)
    {
        var state = OwnerId is { } owner ? playback.Status(id, owner) : null;
        return state is null ? NotFound() : Ok(new { state });
    }

    public sealed record OfficeSettings(
        [Range(0, 100)] int Sass,
        [StringLength(500)] string? Hours,
        [StringLength(500)] string? Location,
        [StringLength(500)] string? Contact);
    public sealed record Question([Required, StringLength(500)] string Text);
    public sealed record NewMessage(
        [Required, StringLength(1000)] string Text,
        [EmailAddress, StringLength(254)] string? ReplyTo);
    public sealed record MotionRequest([Required, StringLength(80)] string Name);
}
