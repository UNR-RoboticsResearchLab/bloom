using System.ComponentModel.DataAnnotations;

namespace bloom.Models;

public sealed class SassyMOffice
{
    public Guid Id { get; set; } = Guid.NewGuid();
    [MaxLength(255)] public string OwnerId { get; set; } = "";
    public Account Owner { get; set; } = null!;
    public int Sass { get; set; } = 45;
    [MaxLength(500)] public string Hours { get; set; } = "";
    [MaxLength(500)] public string Location { get; set; } = "";
    [MaxLength(500)] public string Contact { get; set; } = "";
}

public sealed class SassyMMessage
{
    public Guid Id { get; set; } = Guid.NewGuid();
    public Guid OfficeId { get; set; }
    public SassyMOffice Office { get; set; } = null!;
    [MaxLength(1000)] public string Text { get; set; } = "";
    [MaxLength(254)] public string? ReplyTo { get; set; }
    public DateTime CreatedAtUtc { get; set; } = DateTime.UtcNow;
}
