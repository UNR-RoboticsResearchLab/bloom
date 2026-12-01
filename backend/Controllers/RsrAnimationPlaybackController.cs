using System.Security.Claims;
using System.Security.Cryptography;
using System.Text;
using System.Text.Json;
using bloom.Data;
using bloom.Services;
using Microsoft.AspNetCore.Authorization;
using Microsoft.AspNetCore.Mvc;
using Microsoft.EntityFrameworkCore;
using Microsoft.Extensions.Caching.Memory;

namespace bloom.Controllers;

[ApiController]
[Route("api/rsr-study/animation-playback")]
[ResponseCache(NoStore = true, Location = ResponseCacheLocation.None)]
public sealed class RsrAnimationPlaybackController(
    BloomDbContext db, IRobotSessionService sessions, RsrAnimationPlayback playback, IConfiguration config, IMemoryCache cache)
    : ControllerBase
{
    [HttpPost("sessions/{sessionId:guid}/behaviors/{behaviorId:guid}")]
    [Authorize(Policy = "CookieOnly", Roles = "Admin,admin")]
    public async Task<IActionResult> Play(Guid sessionId, Guid behaviorId, CancellationToken ct)
    {
        var owner = User.FindFirstValue(ClaimTypes.NameIdentifier);
        if (owner is null) return Forbid();
        var session = await sessions.GetSessionAsync(sessionId);
        if (session?.UserId != owner)
            return BadRequest(new { message = "Pair M with this account before playing." });
        var robots = (await sessions.GetSessionRobotsAsync(sessionId)).Distinct().ToArray();
        if (session.ActiveLessonId is not null || robots.Length != 1 || TokenHash(robots[0]) is null)
            return Conflict(new { message = "Pair one playback-enabled M and end any active lesson first." });
        var row = await db.RsrAnimationBehaviors.AsNoTracking().SingleOrDefaultAsync(b => b.Id == behaviorId, ct);
        if (row is null) return NotFound();

        using var document = JsonDocument.Parse(row.PayloadJson);
        var command = playback.Queue(robots[0], sessionId, owner, document.RootElement.Clone());
        return command is null
            ? Conflict(new { message = "M already has a playback request in progress." })
            : Accepted(new { command.Id });
    }

    [HttpGet("{id:guid}")]
    [Authorize(Policy = "CookieOnly", Roles = "Admin,admin")]
    public IActionResult Status(Guid id)
    {
        var owner = User.FindFirstValue(ClaimTypes.NameIdentifier);
        var state = owner is null ? null : playback.Status(id, owner);
        return state is null ? NotFound() : Ok(new { state });
    }

    [HttpPost("robots/{robotId:guid}/next")]
    public async Task<IActionResult> Next(Guid robotId)
    {
        if (!RobotAuthorized(robotId)) return Unauthorized();
        var command = playback.Pending(robotId);
        if (command is null) return NoContent();
        var session = await sessions.GetSessionAsync(command.Session);
        if (session?.UserId != command.Owner || session.ActiveLessonId is not null)
            return NoContent();
        var robots = (await sessions.GetSessionRobotsAsync(command.Session)).Distinct().ToArray();
        if (robots.Length != 1 || robots[0] != robotId || !playback.Deliver(command.Id)) return NoContent();
        return Ok(new { command.Id, command.Behavior });
    }

    [HttpPost("robots/{robotId:guid}/{id:guid}/result")]
    public IActionResult Report(Guid robotId, Guid id, PlaybackResult result)
    {
        if (!RobotAuthorized(robotId)) return Unauthorized();
        return playback.Report(robotId, id, result.Started) ? NoContent() : NotFound();
    }

    [HttpPost("robots/{robotId:guid}/microphone")]
    public async Task<IActionResult> Microphone(Guid robotId, MicrophoneHeartbeat heartbeat)
    {
        if (!RobotAuthorized(robotId)) return Unauthorized();
        if (!SassyMController.TryGetRobotKiosk(cache, robotId, out var link, out var sessionId))
            return NoContent();
        var session = await sessions.GetSessionAsync(sessionId);
        var robots = (await sessions.GetSessionRobotsAsync(sessionId)).Distinct().ToArray();
        if (session?.UserId is null || session.ActiveLessonId is not null || robots.Length != 1 || robots[0] != robotId)
            return NoContent();
        if (heartbeat.Link == link && heartbeat.State is "listening" or "answering" or "error")
            cache.Set(("sassy-m-mic-state", link), heartbeat.State, TimeSpan.FromSeconds(heartbeat.State == "answering" ? 55 : 12));
        return Ok(new { link });
    }

    public sealed record MicrophoneHeartbeat(Guid? Link, string? State);

    private string? TokenHash(Guid robot) => config[$"RsrAnimationPlayback:TokenHashes:{robot:D}"];

    private bool RobotAuthorized(Guid robot)
    {
        var hash = TokenHash(robot);
        var header = Request.Headers.Authorization.ToString();
        if (hash?.Length != 64 || !header.StartsWith("Bearer ", StringComparison.OrdinalIgnoreCase) ||
            header.Length != 71) return false;
        var suppliedHash = Convert.ToHexString(SHA256.HashData(Encoding.UTF8.GetBytes(header[7..])));
        return CryptographicOperations.FixedTimeEquals(
            Encoding.ASCII.GetBytes(hash.ToUpperInvariant()), Encoding.ASCII.GetBytes(suppliedHash));
    }

    public sealed record PlaybackResult(bool Started);
}
