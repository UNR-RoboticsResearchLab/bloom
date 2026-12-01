using System.Security.Claims;
using bloom.Data;
using bloom.Models;
using Microsoft.AspNetCore.Identity;
using Microsoft.EntityFrameworkCore;

namespace bloom.Services;

public sealed class SassyMAccountProvisioner(BloomDbContext db, UserManager<Account> users)
{
    public const string Role = "SassyM";
    public const string PasswordChangeClaim = "sassy-m:must-change-password";

    public async Task<(IdentityResult Result, Guid KioskId)> CreateAsync(
        string name, string email, string temporaryPassword, CancellationToken ct = default)
    {
        var kioskId = Guid.NewGuid();
        email = email.Trim();
        return await db.Database.CreateExecutionStrategy().ExecuteAsync(async () =>
        {
            db.ChangeTracker.Clear();
            if (await db.SassyMOffices.AnyAsync(office => office.Id == kioskId, ct))
                return (IdentityResult.Success, kioskId);
            await using var transaction = await db.Database.BeginTransactionAsync(ct);
            if (await users.FindByEmailAsync(email) is not null || await users.FindByNameAsync(email) is not null)
                return (IdentityResult.Failed(new IdentityError { Description = "This login is already assigned." }), kioskId);
            var account = new Account {
                UserName = email, Email = email, FullName = name.Trim(), Role = Role, CreatedDate = DateTime.UtcNow
            };
            var result = await users.CreateAsync(account, temporaryPassword);
            if (result.Succeeded) result = await users.AddToRoleAsync(account, Role);
            if (result.Succeeded) result = await users.AddClaimAsync(account, new Claim(PasswordChangeClaim, "true"));
            if (!result.Succeeded) return (result, kioskId);
            db.SassyMOffices.Add(new SassyMOffice { Id = kioskId, OwnerId = account.Id });
            await db.SaveChangesAsync(ct);
            await transaction.CommitAsync(ct);
            return (IdentityResult.Success, kioskId);
        });
    }

    public async Task<IdentityResult> ChangeTemporaryPasswordAsync(
        string accountId, string currentPassword, string newPassword, CancellationToken ct)
    {
        if (currentPassword == newPassword)
            return IdentityResult.Failed(new IdentityError { Description = "Choose a different password." });
        return await db.Database.CreateExecutionStrategy().ExecuteAsync(async () =>
        {
            db.ChangeTracker.Clear();
            var user = await users.FindByIdAsync(accountId);
            if (user is null) return IdentityResult.Failed();
            var claims = (await users.GetClaimsAsync(user)).Where(claim => claim.Type == PasswordChangeClaim).ToArray();
            if (claims.Length == 0) return IdentityResult.Failed();
            await using var transaction = await db.Database.BeginTransactionAsync(ct);
            var result = await users.ChangePasswordAsync(user, currentPassword, newPassword);
            if (!result.Succeeded) return result;
            result = await users.RemoveClaimsAsync(user, claims);
            if (result.Succeeded) await transaction.CommitAsync(ct);
            return result;
        });
    }
}
