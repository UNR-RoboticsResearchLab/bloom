using System.ComponentModel.DataAnnotations;
using System.Security.Claims;
using System.Security.Cryptography;
using bloom.Models;
using bloom.Services;
using Microsoft.AspNetCore.Authorization;
using Microsoft.AspNetCore.Identity;
using Microsoft.AspNetCore.Mvc;

namespace bloom.Controllers;

[ApiController]
[Route("api/sassy-m/accounts")]
[Authorize(Policy = "CookieOnly")]
[ResponseCache(NoStore = true, Location = ResponseCacheLocation.None)]
public sealed class SassyMAccountsController(
    SassyMAccountProvisioner accounts, UserManager<Account> users, SignInManager<Account> signIn) : ControllerBase
{
    [HttpPost]
    [Consumes("application/json")]
    [Authorize(Roles = "Admin,admin")]
    public async Task<IActionResult> Create(NewAccount request, CancellationToken ct)
    {
        var password = request.Password ?? ("Aa1!" + Convert.ToBase64String(RandomNumberGenerator.GetBytes(18)));
        var (result, kioskId) = await accounts.CreateAsync(request.Name, request.Email, password, ct);
        if (!result.Succeeded) return BadRequest(new { message = ErrorMessage(result) });
        return Ok(new { kioskId, login = request.Email.Trim(), temporaryPassword = password });
    }

    [HttpPost("password")]
    [Consumes("application/json")]
    [Authorize(Roles = SassyMAccountProvisioner.Role)]
    public async Task<IActionResult> ChangePassword(PasswordSetup request, CancellationToken ct)
    {
        var id = User.FindFirstValue(ClaimTypes.NameIdentifier);
        if (id is null) return Unauthorized();
        var result = await accounts.ChangeTemporaryPasswordAsync(id, request.CurrentPassword, request.NewPassword, ct);
        if (!result.Succeeded)
            return BadRequest(new { message = result.Errors.Any()
                ? ErrorMessage(result) : "A temporary password could not be verified. Sign in again." });
        var account = await users.FindByIdAsync(id);
        if (account is null) return Unauthorized();
        await signIn.RefreshSignInAsync(account);
        return Ok(new { user = new { account.Id, account.Email, account.FullName, account.UserName, account.Role } });
    }

    private static string ErrorMessage(IdentityResult result) =>
        string.Join(" ", result.Errors.Select(error => error.Description));

    public sealed record NewAccount(
        [Required, StringLength(120)] string Name,
        [Required, EmailAddress, StringLength(254)] string Email,
        [StringLength(256)] string? Password);

    public sealed record PasswordSetup(
        [Required, StringLength(256)] string CurrentPassword,
        [Required, StringLength(256, MinimumLength = 12)] string NewPassword);
}
